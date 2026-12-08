#!/usr/bin/env python3
"""
Stage 2 MediaPipe Teleoperation Front-End for the Underactuated Prosthetic Hand.

Implements the host-side vision & UDP architecture for continuous proportional teleoperation:
  1. Scale- & Pose-Invariant Hand Mapping:
     - Normalized pinch aperture r = ||L4 - L8||_2 / ||L0 - L9||_2 (3D world or 2D image landmarks),
       or 3D index + middle finger total joint flexion angles.
     - 2-point timed startup/live calibration ('O' = fully open -> 0 deg, 'C' = fully closed -> theta_max)
       with hard clamping.
  2. Adaptive Jitter Filtering:
     - One-Euro Filter (Casiez et al., CHI 2012) dynamically adapts cutoff frequency with velocity:
       strong smoothing when holding still, near-zero phase lag during rapid opening/closing.
  3. Deterministic Binary UDP Link (<IfB = 9 bytes):
     - struct.pack('<IfB', seq_id, target_deg, mode_flag)
     - Graceful tracking-loss handling: transmits MODE_HOLD with last valid setpoint (never snaps to 0 deg).
     - Matching ESP32 C++ struct:
         struct __attribute__((packed)) TeleopPacket {
             uint32_t seq_id;
             float    target_deg;
             uint8_t  mode_flag; // 0 = HOLD, 1 = TRACK, 2 = ESTOP, 3 = ZERO
         };
  4. Bidirectional Telemetry Ingestion & Benchmark CSV Logging:
     - Non-blocking UDP listener parses binary (<Ifff / <IffffB) or ASCII CSV telemetry from ESP32
       (echo_seq_id, actual_deg, current_A, sea_deflection) to compute round-trip UDP latency and log
       Stage 2 validation datasets.

Hotkeys (in OpenCV window):
  O       2-second calibration for FULLY OPEN hand (maps to theta_open_deg, default 0 deg)
  C       2-second calibration for FULLY CLOSED hand (maps to theta_max_deg)
  F       Toggle One-Euro Filter ON / OFF (useful for Static Hold Jitter benchmarking)
  M       Cycle feature mapping mode (pinch_3d -> pinch_2d -> flexion_3d)
  T       Toggle UDP transmission (ARMED vs DRY-RUN)
  L       Start / Stop CSV telemetry recording
  S       Save active calibration bounds to vision_config.yaml
  Z       Send one-shot MODE_ZERO request & reset target to theta_open_deg
  Space   Toggle Emergency Stop (MODE_ESTOP)
  Q / Esc Safe exit (transmits MODE_HOLD before closing)

Usage:
  python mediapipe_frontend.py
  python mediapipe_frontend.py --ip 192.168.0.107 --port 4210 --theta-max 360 --log
  python mediapipe_frontend.py --self-test
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import socket
import struct
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Deque, Dict, Optional, Tuple

import cv2 as cv
import mediapipe as mp
import numpy as np
import yaml


# =============================================================================
# 1. PROTOCOL CONSTANTS
# =============================================================================
MODE_HOLD: int = 0   # Hand lost or operator hold -> ESP32 holds current position
MODE_TRACK: int = 1  # Active proportional position/force teleoperation
MODE_ESTOP: int = 2  # Immediate motor stop (PWM = 0)
MODE_ZERO: int = 3   # Zero/home request

MODE_NAMES: Dict[int, str] = {
    MODE_HOLD: "HOLD",
    MODE_TRACK: "TRACK",
    MODE_ESTOP: "ESTOP",
    MODE_ZERO: "ZERO",
}

CMD_STRUCT = struct.Struct("<IfB")          # 9 bytes: uint32 seq_id, float32 target_deg, uint8 mode_flag
TEL_STRUCT_16 = struct.Struct("<Ifff")      # 16 bytes: echo_seq_id, actual_deg, current_A, sea_deflection
TEL_STRUCT_21 = struct.Struct("<IffffB")    # 21 bytes: echo_seq_id, actual_deg, current_A, sea_deflection, esp_ms, state

FEATURE_MODES = ("pinch_3d", "pinch_2d", "flexion_3d")
EPSILON = 1e-6


# =============================================================================
# 2. ONE-EURO FILTER (Casiez et al., CHI 2012)
# =============================================================================
class OneEuroFilter:
    """
    Velocity-adaptive first-order low-pass filter.
    Suppresses high-frequency MediaPipe landmark jitter during static holds while
    opening the bandwidth during fast movements to eliminate phase lag.
    """

    def __init__(
        self,
        min_cutoff: float = 1.0,
        beta: float = 2.5,
        d_cutoff: float = 1.5,
    ) -> None:
        self.min_cutoff = float(min_cutoff)
        self.beta = float(beta)
        self.d_cutoff = float(d_cutoff)

        self._x_prev_raw: Optional[float] = None
        self._x_prev_hat: Optional[float] = None
        self._dx_prev_hat: float = 0.0
        self._t_prev: Optional[float] = None
        self.last_cutoff_hz: float = self.min_cutoff

    @staticmethod
    def _alpha(cutoff_hz: float, dt: float) -> float:
        tau = 1.0 / (2.0 * math.pi * max(cutoff_hz, EPSILON))
        return 1.0 / (1.0 + tau / max(dt, EPSILON))

    def reset(self) -> None:
        self._x_prev_raw = None
        self._x_prev_hat = None
        self._dx_prev_hat = 0.0
        self._t_prev = None
        self.last_cutoff_hz = self.min_cutoff

    def filter(self, x: float, t: Optional[float] = None) -> float:
        now = time.perf_counter() if t is None else float(t)

        if self._t_prev is None or self._x_prev_hat is None or self._x_prev_raw is None:
            self._x_prev_raw = x
            self._x_prev_hat = x
            self._dx_prev_hat = 0.0
            self._t_prev = now
            self.last_cutoff_hz = self.min_cutoff
            return x

        dt = now - self._t_prev
        if dt <= EPSILON:
            return self._x_prev_hat

        # 1. Smoothed signal derivative
        dx = (x - self._x_prev_raw) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * self._dx_prev_hat

        # 2. Velocity-adaptive cutoff frequency
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a_x = self._alpha(cutoff, dt)

        # 3. Filtered position
        x_hat = a_x * x + (1.0 - a_x) * self._x_prev_hat

        self._x_prev_raw = x
        self._x_prev_hat = x_hat
        self._dx_prev_hat = dx_hat
        self._t_prev = now
        self.last_cutoff_hz = cutoff
        return x_hat


# =============================================================================
# 3. SCALE- & POSE-INVARIANT HAND FEATURE EXTRACTION
# =============================================================================
@dataclass
class HandMeasurement:
    feature_mode: str
    raw_feature: float
    pinch_px: float
    baseline_px: float
    thumb_tip_px: Tuple[int, int]
    index_tip_px: Tuple[int, int]
    base_start_px: Tuple[int, int]
    base_end_px: Tuple[int, int]


class HandFeatureExtractor:
    """
    Computes scale-invariant (and optionally 3D pose-invariant) hand closure features
    from MediaPipe Hands results.
    """

    def __init__(self, palm_baseline: str = "wrist_to_middle_mcp") -> None:
        self.palm_baseline = palm_baseline

    def _baseline_indices(self) -> Tuple[int, int]:
        # L0 -> L9 (Wrist to Middle MCP) or L5 -> L17 (Index MCP to Pinky MCP palm width)
        if self.palm_baseline == "palm_width":
            return 5, 17
        return 0, 9

    @staticmethod
    def _lm_2d_px(hand_lms: Any, idx: int, width: int, height: int) -> np.ndarray:
        lm = hand_lms.landmark[idx]
        return np.array([lm.x * width, lm.y * height], dtype=np.float64)

    @staticmethod
    def _lm_3d(world_lms: Any, idx: int) -> np.ndarray:
        lm = world_lms.landmark[idx]
        return np.array([lm.x, lm.y, lm.z], dtype=np.float64)

    @staticmethod
    def _joint_angle_deg(p_a: np.ndarray, p_b: np.ndarray, p_c: np.ndarray) -> float:
        """Angle between consecutive bone segments (A -> B) and (B -> C) in degrees (0 = straight)."""
        v1 = p_b - p_a
        v2 = p_c - p_b
        n1 = float(np.linalg.norm(v1))
        n2 = float(np.linalg.norm(v2))
        if n1 <= EPSILON or n2 <= EPSILON:
            return 0.0
        cos_theta = float(np.dot(v1, v2) / (n1 * n2))
        cos_theta = max(-1.0, min(1.0, cos_theta))
        return math.degrees(math.acos(cos_theta))

    @classmethod
    def compute_finger_flexion_3d(cls, world_lms: Any, chain: Tuple[int, int, int, int, int]) -> float:
        """
        Total flexion angle (deg) across MCP, PIP, and DIP joints for a finger landmark chain
        (e.g., [0, 5, 6, 7, 8] for Index or [0, 9, 10, 11, 12] for Middle).
        """
        pts = [cls._lm_3d(world_lms, idx) for idx in chain]
        mcp_flex = cls._joint_angle_deg(pts[0], pts[1], pts[2])
        pip_flex = cls._joint_angle_deg(pts[1], pts[2], pts[3])
        dip_flex = cls._joint_angle_deg(pts[2], pts[3], pts[4])
        return mcp_flex + pip_flex + dip_flex

    def extract(
        self,
        hand_lms: Any,
        world_lms: Optional[Any],
        frame_width: int,
        frame_height: int,
        feature_mode: str,
    ) -> HandMeasurement:
        b0, b1 = self._baseline_indices()

        p4_px = self._lm_2d_px(hand_lms, 4, frame_width, frame_height)
        p8_px = self._lm_2d_px(hand_lms, 8, frame_width, frame_height)
        pb0_px = self._lm_2d_px(hand_lms, b0, frame_width, frame_height)
        pb1_px = self._lm_2d_px(hand_lms, b1, frame_width, frame_height)

        pinch_px = float(np.linalg.norm(p4_px - p8_px))
        baseline_px = max(float(np.linalg.norm(pb0_px - pb1_px)), EPSILON)
        ratio_2d = pinch_px / baseline_px

        if feature_mode == "pinch_3d" and world_lms is not None:
            p4_3d = self._lm_3d(world_lms, 4)
            p8_3d = self._lm_3d(world_lms, 8)
            pb0_3d = self._lm_3d(world_lms, b0)
            pb1_3d = self._lm_3d(world_lms, b1)
            baseline_3d = max(float(np.linalg.norm(pb0_3d - pb1_3d)), EPSILON)
            raw_feature = float(np.linalg.norm(p4_3d - p8_3d)) / baseline_3d
        elif feature_mode == "flexion_3d" and world_lms is not None:
            idx_flex = self.compute_finger_flexion_3d(world_lms, (0, 5, 6, 7, 8))
            mid_flex = self.compute_finger_flexion_3d(world_lms, (0, 9, 10, 11, 12))
            raw_feature = 0.5 * (idx_flex + mid_flex)
        else:
            # Fallback or explicit pinch_2d: r = ||L4 - L8||_2 / ||L0 - L9||_2
            raw_feature = ratio_2d

        return HandMeasurement(
            feature_mode=feature_mode,
            raw_feature=raw_feature,
            pinch_px=pinch_px,
            baseline_px=baseline_px,
            thumb_tip_px=(int(p4_px[0]), int(p4_px[1])),
            index_tip_px=(int(p8_px[0]), int(p8_px[1])),
            base_start_px=(int(pb0_px[0]), int(pb0_px[1])),
            base_end_px=(int(pb1_px[0]), int(pb1_px[1])),
        )


# =============================================================================
# 4. 2-POINT STARTUP / LIVE CALIBRATOR & SETPOINT MAPPER
# =============================================================================
class TwoPointCalibrator:
    """
    Manages 2-point timed calibration ('O' = fully open -> theta_open_deg,
    'C' = fully closed -> theta_max_deg) and clamped linear mapping.
    """

    def __init__(
        self,
        bounds_by_mode: Dict[str, Dict[str, float]],
        theta_open_deg: float = 0.0,
        theta_max_deg: float = 360.0,
        duration_s: float = 2.0,
    ) -> None:
        self.bounds: Dict[str, Dict[str, float]] = {}
        for mode in FEATURE_MODES:
            cfg = bounds_by_mode.get(mode, {})
            default_open = 25.0 if mode == "flexion_3d" else 1.15
            default_closed = 210.0 if mode == "flexion_3d" else 0.18
            self.bounds[mode] = {
                "open_val": float(cfg.get("open_val", default_open)),
                "closed_val": float(cfg.get("closed_val", default_closed)),
            }

        self.theta_open_deg = float(theta_open_deg)
        self.theta_max_deg = float(theta_max_deg)
        self.duration_s = max(float(duration_s), 0.1)

        self.active_target: Optional[str] = None  # "open_val" or "closed_val"
        self._active_mode: Optional[str] = None
        self._start_time: float = 0.0
        self._samples: list[float] = []

    def start_capture(self, target_key: str, feature_mode: str, now: Optional[float] = None) -> None:
        if target_key not in ("open_val", "closed_val"):
            raise ValueError(f"Unsupported calibration target: {target_key}")
        self.active_target = target_key
        self._active_mode = feature_mode
        self._start_time = time.perf_counter() if now is None else now
        self._samples.clear()

    def feed_sample(self, raw_feature: float, feature_mode: str, now: Optional[float] = None) -> Tuple[bool, float]:
        """
        Feeds a live sample if calibration is in progress.
        Returns (completed_just_now, progress_fraction_0_to_1).
        """
        if self.active_target is None or self._active_mode != feature_mode:
            return False, 0.0

        t_now = time.perf_counter() if now is None else now
        self._samples.append(float(raw_feature))
        elapsed = t_now - self._start_time
        progress = min(1.0, max(0.0, elapsed / self.duration_s))

        if elapsed >= self.duration_s and len(self._samples) > 0:
            # Use median to reject single-frame MediaPipe outliers during calibration
            calibrated_val = float(np.median(np.asarray(self._samples, dtype=np.float64)))
            self.bounds[feature_mode][self.active_target] = calibrated_val
            self.active_target = None
            self._active_mode = None
            self._samples.clear()
            return True, 1.0

        return False, progress

    def map_to_closure(self, raw_feature: float, feature_mode: str) -> float:
        """
        Maps raw_feature linearly onto normalized closure u in [0.0, 1.0] with hard clamping:
          u = 0.0 -> Fully OPEN hand (open_val)
          u = 1.0 -> Fully CLOSED hand (closed_val)
        Works identically whether open_val > closed_val (pinch aperture r)
        or open_val < closed_val (3D finger flexion angle).
        """
        b = self.bounds[feature_mode]
        open_val = b["open_val"]
        closed_val = b["closed_val"]
        span = closed_val - open_val
        if abs(span) <= EPSILON:
            return 0.0
        u = (raw_feature - open_val) / span
        return max(0.0, min(1.0, u))

    def closure_to_angle(self, closure_u: float) -> float:
        u_clamped = max(0.0, min(1.0, closure_u))
        return self.theta_open_deg + u_clamped * (self.theta_max_deg - self.theta_open_deg)

    def map_to_angle(self, raw_feature: float, feature_mode: str) -> Tuple[float, float]:
        """Returns (closure_u, target_deg)."""
        u = self.map_to_closure(raw_feature, feature_mode)
        return u, self.closure_to_angle(u)


# =============================================================================
# 5. BIDIRECTIONAL UDP LINK (BINARY <IfB COMMANDS + TELEMETRY ECHO RECEIVER)
# =============================================================================
@dataclass
class ESP32Telemetry:
    echo_seq_id: int = 0
    actual_deg: float = float("nan")
    current_A: float = float("nan")
    sea_deflection: float = float("nan")
    esp_ms: float = float("nan")
    contact_state: int = 0
    udp_rtt_ms: float = float("nan")
    last_rx_time: float = 0.0


class UDPTwinLink:
    """
    Sends 9-byte binary command structs (<IfB) to the ESP32 and polls non-blocking
    telemetry return packets to measure round-trip UDP latency and log state.
    """

    def __init__(
        self,
        esp32_ip: str,
        udp_port: int = 4210,
        local_bind_port: int = 4211,
        protocol: str = "binary",
    ) -> None:
        self.esp32_ip = esp32_ip
        self.udp_port = int(udp_port)
        self.local_bind_port = int(local_bind_port)
        self.protocol = protocol.lower()

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(("0.0.0.0", self.local_bind_port))
        except OSError:
            # Fallback to ephemeral port if 4211 is already in use or restricted
            try:
                self.sock.bind(("0.0.0.0", 0))
            except OSError:
                pass
        # Prevent Windows ICMP Port Unreachable (WSAECONNRESET / 10054) from disrupting recvfrom()
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            try:
                self.sock.ioctl(socket.SIO_UDP_CONNRESET, False)
            except OSError:
                pass
        self.sock.setblocking(False)

        self.seq_id: int = 0
        self._sent_times: Dict[int, float] = {}
        self._sent_order: Deque[int] = deque(maxlen=512)
        self.latest_telemetry = ESP32Telemetry()
        self.tx_error_count: int = 0

    @staticmethod
    def pack_binary_command(seq_id: int, target_deg: float, mode_flag: int) -> bytes:
        return CMD_STRUCT.pack(seq_id & 0xFFFFFFFF, float(target_deg), int(mode_flag) & 0xFF)

    def send_command(self, target_deg: float, mode_flag: int) -> int:
        self.seq_id = (self.seq_id + 1) & 0xFFFFFFFF
        t_send = time.perf_counter()

        if self.protocol == "ascii":
            payload = f"{self.seq_id},{target_deg:.2f},{MODE_NAMES.get(mode_flag, 'HOLD')}\n".encode("ascii")
        else:
            payload = self.pack_binary_command(self.seq_id, target_deg, mode_flag)

        try:
            self.sock.sendto(payload, (self.esp32_ip, self.udp_port))
            self._sent_times[self.seq_id] = t_send
            self._sent_order.append(self.seq_id)
            while len(self._sent_times) > 512 and self._sent_order:
                oldest = self._sent_order.popleft()
                self._sent_times.pop(oldest, None)
        except OSError:
            self.tx_error_count += 1

        return self.seq_id

    def poll_telemetry(self) -> Optional[ESP32Telemetry]:
        """Drains any queued UDP packets from the ESP32 and retains the freshest state."""
        updated = False
        while True:
            try:
                data, _ = self.sock.recvfrom(256)
            except (BlockingIOError, ConnectionResetError, OSError):
                break

            t_rx = time.perf_counter()
            parsed = self._parse_telemetry_payload(data, t_rx)
            if parsed is not None:
                self.latest_telemetry = parsed
                updated = True

        return self.latest_telemetry if updated else None

    def _parse_telemetry_payload(self, data: bytes, t_rx: float) -> Optional[ESP32Telemetry]:
        tel = ESP32Telemetry(last_rx_time=t_rx)

        is_prefixed_ascii = data.startswith((b"TEL,", b"tel,"))
        if not is_prefixed_ascii and len(data) == TEL_STRUCT_21.size:
            seq, actual, cur, sea, esp_ms, state = TEL_STRUCT_21.unpack(data)
            tel.echo_seq_id = int(seq)
            tel.actual_deg = float(actual)
            tel.current_A = float(cur)
            tel.sea_deflection = float(sea)
            tel.esp_ms = float(esp_ms)
            tel.contact_state = int(state)
        elif not is_prefixed_ascii and len(data) == TEL_STRUCT_16.size:
            seq, actual, cur, sea = TEL_STRUCT_16.unpack(data)
            tel.echo_seq_id = int(seq)
            tel.actual_deg = float(actual)
            tel.current_A = float(cur)
            tel.sea_deflection = float(sea)
        else:
            # Comma-separated ASCII fallback: "[TEL,]seq_id,actual_deg,current_A,sea_deflection[,esp_ms]"
            try:
                text = data.decode("utf-8", errors="ignore").strip()
                if text.upper().startswith("TEL,"):
                    text = text[4:]
                parts = [p.strip() for p in text.split(",") if p.strip()]
                if len(parts) >= 4:
                    tel.echo_seq_id = int(float(parts[0]))
                    tel.actual_deg = float(parts[1])
                    tel.current_A = float(parts[2])
                    tel.sea_deflection = float(parts[3])
                    if len(parts) >= 5:
                        tel.esp_ms = float(parts[4])
                else:
                    return None
            except ValueError:
                return None

        t_sent = self._sent_times.get(tel.echo_seq_id)
        if t_sent is not None:
            tel.udp_rtt_ms = (t_rx - t_sent) * 1000.0

        return tel

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass


# =============================================================================
# 6. CSV BENCHMARK LOGGER
# =============================================================================
class TelemetryCSVLogger:
    """
    Logs synchronized vision + ESP32 telemetry for Stage 2 validation benchmarks:
    Latency, Dynamic Tracking RMSE/Phase Lag, Static Hold Jitter, and Grasp Transitions.
    """

    COLUMNS = [
        "timestamp",
        "elapsed_s",
        "seq_id",
        "mode",
        "filter_enabled",
        "feature_mode",
        "raw_feature",
        "closure_raw",
        "closure_filtered",
        "raw_target_deg",
        "target_deg",
        "actual_deg",
        "current_A",
        "sea_deflection",
        "contact_state",
        "mp_inference_ms",
        "udp_rtt_ms",
        "e2e_est_ms",
        "one_euro_cutoff_hz",
        "fps",
    ]

    def __init__(self, log_dir: Path) -> None:
        self.log_dir = log_dir
        self._file: Optional[Any] = None
        self._writer: Optional[csv.writer] = None
        self.active_path: Optional[Path] = None
        self._t0: float = 0.0
        self.row_count: int = 0

    @property
    def is_recording(self) -> bool:
        return self._writer is not None

    def start(self) -> Path:
        if self.is_recording and self.active_path is not None:
            return self.active_path
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.active_path = self.log_dir / f"vision_teleop_{stamp}.csv"
        self._file = open(self.active_path, mode="w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.COLUMNS)
        self._t0 = time.perf_counter()
        self.row_count = 0
        return self.active_path

    def log_row(
        self,
        *,
        seq_id: int,
        mode_flag: int,
        filter_enabled: bool,
        feature_mode: str,
        raw_feature: float,
        closure_raw: float,
        closure_filtered: float,
        raw_target_deg: float,
        target_deg: float,
        telemetry: ESP32Telemetry,
        mp_inference_ms: float,
        cutoff_hz: float,
        fps: float,
    ) -> None:
        if self._writer is None:
            return

        now_wall = time.time()
        elapsed_s = time.perf_counter() - self._t0
        e2e_est_ms = (
            mp_inference_ms + 0.5 * telemetry.udp_rtt_ms
            if not math.isnan(telemetry.udp_rtt_ms)
            else float("nan")
        )

        def _fmt(val: float, digits: int = 4) -> str:
            return "" if math.isnan(val) else f"{val:.{digits}f}"

        self._writer.writerow([
            f"{now_wall:.6f}",
            f"{elapsed_s:.4f}",
            seq_id,
            MODE_NAMES.get(mode_flag, str(mode_flag)),
            int(filter_enabled),
            feature_mode,
            _fmt(raw_feature, 5),
            _fmt(closure_raw, 5),
            _fmt(closure_filtered, 5),
            _fmt(raw_target_deg, 3),
            _fmt(target_deg, 3),
            _fmt(telemetry.actual_deg, 3),
            _fmt(telemetry.current_A, 4),
            _fmt(telemetry.sea_deflection, 4),
            telemetry.contact_state,
            f"{mp_inference_ms:.2f}",
            _fmt(telemetry.udp_rtt_ms, 2),
            _fmt(e2e_est_ms, 2),
            f"{cutoff_hz:.2f}",
            f"{fps:.1f}",
        ])
        self.row_count += 1
        if self.row_count % 50 == 0 and self._file is not None:
            self._file.flush()

    def stop(self) -> Optional[Path]:
        finished_path = self.active_path
        if self._file is not None:
            try:
                self._file.flush()
                self._file.close()
            except OSError:
                pass
        self._file = None
        self._writer = None
        return finished_path


# =============================================================================
# 7. CONFIGURATION LOADER / SAVER
# =============================================================================
DEFAULT_CONFIG: Dict[str, Any] = {
    "network": {
        "esp32_ip": "192.168.0.107",
        "udp_port": 4210,
        "local_bind_port": 4211,
        "protocol": "binary",
        "tx_enabled_on_start": True,
    },
    "camera": {
        "device_index": 0,
        "width": 1280,
        "height": 720,
        "mirror": True,
    },
    "mediapipe": {
        "model_complexity": 1,
        "min_detection_confidence": 0.65,
        "min_tracking_confidence": 0.65,
    },
    "mapping": {
        "feature_mode": "pinch_3d",
        "palm_baseline": "wrist_to_middle_mcp",
        "theta_open_deg": 0.0,
        "theta_max_deg": 360.0,
        "calibration": {
            "calibration_duration_s": 2.0,
            "pinch_3d": {"open_val": 1.15, "closed_val": 0.18},
            "pinch_2d": {"open_val": 1.25, "closed_val": 0.15},
            "flexion_3d": {"open_val": 25.0, "closed_val": 210.0},
        },
    },
    "filter": {
        "enabled": True,
        "min_cutoff_hz": 1.0,
        "beta": 2.5,
        "d_cutoff_hz": 1.5,
        "tracking_loss_reset_s": 0.5,
    },
    "logging": {
        "log_dir": "logs",
        "auto_start": False,
    },
}


def deep_merge(base: Dict[str, Any], override: Dict[str, Any]) -> Dict[str, Any]:
    out = dict(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def load_config(config_path: Path) -> Dict[str, Any]:
    if not config_path.exists():
        return deep_merge(DEFAULT_CONFIG, {})
    with open(config_path, "r", encoding="utf-8") as f:
        loaded = yaml.safe_load(f) or {}
    return deep_merge(DEFAULT_CONFIG, loaded)


def save_calibration_to_yaml(config_path: Path, cfg: Dict[str, Any], calibrator: TwoPointCalibrator, feature_mode: str) -> None:
    cfg["mapping"]["feature_mode"] = feature_mode
    cfg["mapping"]["theta_open_deg"] = calibrator.theta_open_deg
    cfg["mapping"]["theta_max_deg"] = calibrator.theta_max_deg
    for mode, vals in calibrator.bounds.items():
        cfg["mapping"]["calibration"][mode] = {
            "open_val": round(float(vals["open_val"]), 4),
            "closed_val": round(float(vals["closed_val"]), 4),
        }
    with open(config_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, sort_keys=False)


# =============================================================================
# 8. MAIN MEDIAPIPE TELEOPERATION FRONT-END
# =============================================================================
class MediaPipeTeleopFrontend:
    def __init__(self, cfg: Dict[str, Any], config_path: Path) -> None:
        self.cfg = cfg
        self.config_path = config_path
        self.base_dir = config_path.parent

        net_cfg = cfg["network"]
        map_cfg = cfg["mapping"]
        cal_cfg = map_cfg["calibration"]
        flt_cfg = cfg["filter"]
        log_cfg = cfg["logging"]

        self.feature_mode: str = str(map_cfg["feature_mode"])
        if self.feature_mode not in FEATURE_MODES:
            self.feature_mode = "pinch_3d"

        self.extractor = HandFeatureExtractor(palm_baseline=str(map_cfg["palm_baseline"]))
        self.calibrator = TwoPointCalibrator(
            bounds_by_mode=cal_cfg,
            theta_open_deg=float(map_cfg["theta_open_deg"]),
            theta_max_deg=float(map_cfg["theta_max_deg"]),
            duration_s=float(cal_cfg.get("calibration_duration_s", 2.0)),
        )
        self.one_euro = OneEuroFilter(
            min_cutoff=float(flt_cfg["min_cutoff_hz"]),
            beta=float(flt_cfg["beta"]),
            d_cutoff=float(flt_cfg["d_cutoff_hz"]),
        )
        self.filter_enabled: bool = bool(flt_cfg["enabled"])
        self.tracking_loss_reset_s: float = float(flt_cfg.get("tracking_loss_reset_s", 0.5))

        self.udp = UDPTwinLink(
            esp32_ip=str(net_cfg["esp32_ip"]),
            udp_port=int(net_cfg["udp_port"]),
            local_bind_port=int(net_cfg.get("local_bind_port", 4211)),
            protocol=str(net_cfg.get("protocol", "binary")),
        )
        self.tx_enabled: bool = bool(net_cfg.get("tx_enabled_on_start", True))

        raw_log_dir = Path(str(log_cfg.get("log_dir", "logs")))
        resolved_log_dir = raw_log_dir if raw_log_dir.is_absolute() else (self.base_dir / raw_log_dir)
        self.logger = TelemetryCSVLogger(resolved_log_dir)
        if bool(log_cfg.get("auto_start", False)):
            path = self.logger.start()
            print(f"[LOG] Recording telemetry to: {path}")

        # Runtime state
        self.estop_latched: bool = False
        self.last_hand_seen_time: Optional[float] = None
        self.last_valid_target_deg: float = self.calibrator.theta_open_deg
        self.last_raw_target_deg: float = self.calibrator.theta_open_deg
        self.last_closure_raw: float = 0.0
        self.last_closure_filtered: float = 0.0
        self.last_raw_feature: float = float("nan")
        self.status_banner: str = "Press 'O' (Open) and 'C' (Closed) for 2s calibration"
        self.status_banner_until: float = time.perf_counter() + 6.0

    def _set_banner(self, msg: str, duration_s: float = 3.0) -> None:
        self.status_banner = msg
        self.status_banner_until = time.perf_counter() + duration_s
        print(f"[VISION] {msg}")

    def _draw_hud(
        self,
        frame: np.ndarray,
        measurement: Optional[HandMeasurement],
        mode_flag: int,
        cal_progress: float,
        mp_inference_ms: float,
        fps: float,
    ) -> None:
        h, w, _ = frame.shape

        # 1. Draw anatomical reference baseline & pinch aperture vector
        if measurement is not None:
            cv.line(frame, measurement.base_start_px, measurement.base_end_px, (255, 220, 0), 2, cv.LINE_AA)
            u = self.last_closure_filtered
            pinch_color = (0, int(255 * (1.0 - u)), int(255 * u))  # Green (open) -> Red/Orange (closed)
            cv.line(frame, measurement.thumb_tip_px, measurement.index_tip_px, pinch_color, 3, cv.LINE_AA)
            cv.circle(frame, measurement.thumb_tip_px, 6, pinch_color, -1, cv.LINE_AA)
            cv.circle(frame, measurement.index_tip_px, 6, pinch_color, -1, cv.LINE_AA)

        # 2. Semi-transparent telemetry overlay box
        panel_w = min(470, w - 20)
        panel_h = 250
        overlay = frame.copy()
        cv.rectangle(overlay, (12, 12), (12 + panel_w, 12 + panel_h), (20, 20, 24), -1)
        cv.addWeighted(overlay, 0.76, frame, 0.24, 0, frame)
        cv.rectangle(frame, (12, 12), (12 + panel_w, 12 + panel_h), (80, 80, 95), 1)

        # Mode badge color
        if mode_flag == MODE_ESTOP:
            badge_text, badge_color = "E-STOP ACTIVE", (0, 0, 255)
        elif not self.tx_enabled:
            badge_text, badge_color = "DRY-RUN (UDP PAUSED)", (180, 180, 180)
        elif mode_flag == MODE_TRACK:
            badge_text, badge_color = "TRACKING (UDP LIVE)", (60, 220, 80)
        else:
            badge_text, badge_color = "HOLD (NO HAND - SAFE)", (0, 190, 255)

        cv.putText(frame, badge_text, (26, 40), cv.FONT_HERSHEY_SIMPLEX, 0.68, badge_color, 2, cv.LINE_AA)

        if self.logger.is_recording:
            cv.circle(frame, (panel_w - 45, 33), 6, (0, 0, 255), -1, cv.LINE_AA)
            cv.putText(frame, "REC", (panel_w - 32, 39), cv.FONT_HERSHEY_SIMPLEX, 0.52, (80, 80, 255), 2, cv.LINE_AA)

        b = self.calibrator.bounds[self.feature_mode]
        feat_str = "--" if math.isnan(self.last_raw_feature) else f"{self.last_raw_feature:.3f}"
        flt_state = f"ON (fc={self.one_euro.last_cutoff_hz:.1f}Hz)" if self.filter_enabled else "OFF (RAW)"

        lines = [
            f"Feature [{self.feature_mode}]: {feat_str}  (O={b['open_val']:.2f}, C={b['closed_val']:.2f})",
            f"One-Euro Filter: {flt_state}",
            f"Target Angle: {self.last_valid_target_deg:6.1f} deg  (Raw: {self.last_raw_target_deg:6.1f} deg)",
            f"Timing: {fps:4.1f} FPS | MP: {mp_inference_ms:4.1f} ms | Seq: {self.udp.seq_id}",
            f"UDP -> {self.udp.esp32_ip}:{self.udp.udp_port} ({self.udp.protocol.upper()} 9B)",
        ]

        tel = self.udp.latest_telemetry
        if tel.last_rx_time > 0 and (time.perf_counter() - tel.last_rx_time) < 2.0:
            rtt_s = "--" if math.isnan(tel.udp_rtt_ms) else f"{tel.udp_rtt_ms:.1f}ms"
            lines.append(
                f"ESP32: {tel.actual_deg:5.1f} deg | {tel.current_A:4.2f} A | SEA:{tel.sea_deflection:5.2f} | RTT:{rtt_s}"
            )
        else:
            lines.append("ESP32 Telemetry: waiting for return packets...")

        y = 66
        for text in lines:
            cv.putText(frame, text, (26, y), cv.FONT_HERSHEY_SIMPLEX, 0.47, (230, 230, 235), 1, cv.LINE_AA)
            y += 24

        # 3. Horizontal closure setpoint bar (Filtered vs Raw marker)
        bar_x0, bar_y0 = 26, 222
        bar_w, bar_h = panel_w - 30, 18
        cv.rectangle(frame, (bar_x0, bar_y0), (bar_x0 + bar_w, bar_y0 + bar_h), (55, 55, 65), -1)

        fill_w = int(bar_w * max(0.0, min(1.0, self.last_closure_filtered)))
        cv.rectangle(frame, (bar_x0, bar_y0), (bar_x0 + fill_w, bar_y0 + bar_h), (60, 200, 110), -1)

        raw_marker_x = bar_x0 + int(bar_w * max(0.0, min(1.0, self.last_closure_raw)))
        cv.line(frame, (raw_marker_x, bar_y0 - 3), (raw_marker_x, bar_y0 + bar_h + 3), (255, 120, 255), 2)
        cv.rectangle(frame, (bar_x0, bar_y0), (bar_x0 + bar_w, bar_y0 + bar_h), (140, 140, 155), 1)

        # 4. Calibration progress bar (if active)
        if self.calibrator.active_target is not None:
            pose_label = "FULLY OPEN (0 deg)" if self.calibrator.active_target == "open_val" else "FULLY CLOSED (theta_max)"
            cal_box_y = 278
            cv.rectangle(frame, (12, cal_box_y), (12 + panel_w, cal_box_y + 52), (30, 45, 55), -1)
            cv.putText(
                frame,
                f"HOLD {pose_label}: {int(cal_progress * 100)}%",
                (26, cal_box_y + 22),
                cv.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 230, 255),
                2,
                cv.LINE_AA,
            )
            p_w = int((panel_w - 28) * cal_progress)
            cv.rectangle(frame, (26, cal_box_y + 32), (26 + p_w, cal_box_y + 44), (0, 220, 255), -1)
        elif time.perf_counter() < self.status_banner_until:
            cv.putText(
                frame,
                self.status_banner,
                (16, 286),
                cv.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 230, 255),
                2,
                cv.LINE_AA,
            )

        # 5. Bottom controls bar
        footer = "[O] Open Cal  [C] Close Cal  [F] 1-Euro  [M] Mode  [T] TX  [L] Log  [S] Save  [Space] E-Stop  [Q] Quit"
        cv.rectangle(frame, (0, h - 30), (w, h), (18, 18, 22), -1)
        cv.putText(frame, footer, (14, h - 10), cv.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 210), 1, cv.LINE_AA)

    def _handle_key(self, key: int) -> bool:
        """Processes hotkeys. Returns False when user requests exit."""
        if key in (ord("q"), ord("Q"), 27):  # Q or Esc
            return False
        if key in (ord("o"), ord("O")):
            self.calibrator.start_capture("open_val", self.feature_mode)
            self._set_banner(f"Hold hand FULLY OPEN for {self.calibrator.duration_s:.1f}s...", self.calibrator.duration_s + 0.5)
        elif key in (ord("c"), ord("C")):
            self.calibrator.start_capture("closed_val", self.feature_mode)
            self._set_banner(f"Hold hand FULLY CLOSED for {self.calibrator.duration_s:.1f}s...", self.calibrator.duration_s + 0.5)
        elif key in (ord("f"), ord("F")):
            self.filter_enabled = not self.filter_enabled
            self.one_euro.reset()
            self._set_banner(f"One-Euro Filter {'ENABLED' if self.filter_enabled else 'DISABLED (RAW)'}")
        elif key in (ord("m"), ord("M")):
            idx = (FEATURE_MODES.index(self.feature_mode) + 1) % len(FEATURE_MODES)
            self.feature_mode = FEATURE_MODES[idx]
            self.one_euro.reset()
            self._set_banner(f"Switched feature mode -> {self.feature_mode}")
        elif key in (ord("t"), ord("T")):
            self.tx_enabled = not self.tx_enabled
            if not self.tx_enabled:
                self.udp.send_command(self.last_valid_target_deg, MODE_HOLD)
            self._set_banner(f"UDP Transmission {'ARMED' if self.tx_enabled else 'PAUSED (HOLD sent)'}")
        elif key in (ord("l"), ord("L")):
            if self.logger.is_recording:
                saved = self.logger.stop()
                self._set_banner(f"Saved CSV log: {saved.name if saved else ''}", 4.0)
            else:
                started = self.logger.start()
                self._set_banner(f"Recording CSV: {started.name}", 4.0)
        elif key in (ord("s"), ord("S")):
            save_calibration_to_yaml(self.config_path, self.cfg, self.calibrator, self.feature_mode)
            self._set_banner(f"Saved calibration to {self.config_path.name}")
        elif key in (ord("z"), ord("Z")):
            self.estop_latched = False
            self.last_valid_target_deg = self.calibrator.theta_open_deg
            self.one_euro.reset()
            if self.tx_enabled:
                self.udp.send_command(self.calibrator.theta_open_deg, MODE_ZERO)
            self._set_banner("Sent MODE_ZERO / reset setpoint to open")
        elif key == ord(" "):
            self.estop_latched = not self.estop_latched
            if self.estop_latched and self.tx_enabled:
                self.udp.send_command(self.last_valid_target_deg, MODE_ESTOP)
            self._set_banner("EMERGENCY STOP LATCHED (press Space to release)" if self.estop_latched else "E-Stop released")
        return True

    def run(self) -> int:
        cam_cfg = self.cfg["camera"]
        mp_cfg = self.cfg["mediapipe"]

        cap = cv.VideoCapture(int(cam_cfg["device_index"]))
        cap.set(cv.CAP_PROP_FRAME_WIDTH, int(cam_cfg.get("width", 1280)))
        cap.set(cv.CAP_PROP_FRAME_HEIGHT, int(cam_cfg.get("height", 720)))

        if not cap.isOpened():
            print(f"[ERROR] Could not open webcam index {cam_cfg['device_index']}.", file=sys.stderr)
            self.udp.close()
            return 1

        mp_hands = mp.solutions.hands
        mp_draw = mp.solutions.drawing_utils
        mp_styles = mp.solutions.drawing_styles

        hands = mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            model_complexity=int(mp_cfg.get("model_complexity", 1)),
            min_detection_confidence=float(mp_cfg.get("min_detection_confidence", 0.65)),
            min_tracking_confidence=float(mp_cfg.get("min_tracking_confidence", 0.65)),
        )

        mirror = bool(cam_cfg.get("mirror", True))
        prev_frame_time = time.perf_counter()
        fps_ema = 30.0

        print(
            f"[VISION] Started MediaPipe Teleop Front-End | Target {self.udp.esp32_ip}:{self.udp.udp_port} "
            f"| Mode={self.feature_mode} | Range=[{self.calibrator.theta_open_deg}, {self.calibrator.theta_max_deg}] deg"
        )

        try:
            while True:
                ok, frame = cap.read()
                if not ok or frame is None:
                    continue

                now = time.perf_counter()
                dt_frame = max(now - prev_frame_time, EPSILON)
                prev_frame_time = now
                fps_ema = 0.9 * fps_ema + 0.1 * (1.0 / dt_frame)

                if mirror:
                    frame = cv.flip(frame, 1)

                h, w, _ = frame.shape
                frame_rgb = cv.cvtColor(frame, cv.COLOR_BGR2RGB)
                frame_rgb.flags.writeable = False

                t_mp0 = time.perf_counter()
                results = hands.process(frame_rgb)
                mp_inference_ms = (time.perf_counter() - t_mp0) * 1000.0

                # Poll any incoming ESP32 UDP telemetry datagrams
                self.udp.poll_telemetry()

                measurement: Optional[HandMeasurement] = None
                cal_progress = 0.0

                if results.multi_hand_landmarks:
                    hand_lms = results.multi_hand_landmarks[0]
                    world_lms = (
                        results.multi_hand_world_landmarks[0]
                        if results.multi_hand_world_landmarks
                        else None
                    )

                    mp_draw.draw_landmarks(
                        frame,
                        hand_lms,
                        mp_hands.HAND_CONNECTIONS,
                        mp_styles.get_default_hand_landmarks_style(),
                        mp_styles.get_default_hand_connections_style(),
                    )

                    # Reset One-Euro history if returning from prolonged tracking loss
                    if (
                        self.last_hand_seen_time is not None
                        and (now - self.last_hand_seen_time) > self.tracking_loss_reset_s
                    ):
                        self.one_euro.reset()
                    self.last_hand_seen_time = now

                    measurement = self.extractor.extract(hand_lms, world_lms, w, h, self.feature_mode)
                    self.last_raw_feature = measurement.raw_feature

                    # Update active 2-second calibration if running
                    cal_done, cal_progress = self.calibrator.feed_sample(
                        measurement.raw_feature, self.feature_mode, now=now
                    )
                    if cal_done:
                        b = self.calibrator.bounds[self.feature_mode]
                        self._set_banner(
                            f"Calibrated {self.feature_mode}: Open={b['open_val']:.3f}, Closed={b['closed_val']:.3f}"
                        )

                    # Map raw feature -> normalized closure [0, 1] -> One-Euro filter -> clamped degrees
                    u_raw = self.calibrator.map_to_closure(measurement.raw_feature, self.feature_mode)
                    u_flt = self.one_euro.filter(u_raw, t=now) if self.filter_enabled else u_raw
                    u_flt = max(0.0, min(1.0, u_flt))

                    self.last_closure_raw = u_raw
                    self.last_closure_filtered = u_flt
                    self.last_raw_target_deg = self.calibrator.closure_to_angle(u_raw)
                    self.last_valid_target_deg = self.calibrator.closure_to_angle(u_flt)

                    mode_flag = MODE_ESTOP if self.estop_latched else MODE_TRACK
                else:
                    # Graceful tracking-loss handling: hold last valid angle, send MODE_HOLD (never snap to 0 deg)
                    self.last_raw_feature = float("nan")
                    mode_flag = MODE_ESTOP if self.estop_latched else MODE_HOLD

                seq_sent = 0
                if self.tx_enabled:
                    seq_sent = self.udp.send_command(self.last_valid_target_deg, mode_flag)

                self.logger.log_row(
                    seq_id=seq_sent,
                    mode_flag=mode_flag,
                    filter_enabled=self.filter_enabled,
                    feature_mode=self.feature_mode,
                    raw_feature=self.last_raw_feature,
                    closure_raw=self.last_closure_raw,
                    closure_filtered=self.last_closure_filtered,
                    raw_target_deg=self.last_raw_target_deg,
                    target_deg=self.last_valid_target_deg,
                    telemetry=self.udp.latest_telemetry,
                    mp_inference_ms=mp_inference_ms,
                    cutoff_hz=self.one_euro.last_cutoff_hz,
                    fps=fps_ema,
                )

                self._draw_hud(frame, measurement, mode_flag, cal_progress, mp_inference_ms, fps_ema)
                cv.imshow("Stage 2 MediaPipe Prosthetic Teleoperation", frame)

                key = cv.waitKey(1) & 0xFF
                if key != 0xFF and not self._handle_key(key):
                    break
        finally:
            # Safe shutdown: notify ESP32 to HOLD current shaft angle before closing socket
            if self.tx_enabled:
                self.udp.send_command(self.last_valid_target_deg, MODE_HOLD)
            saved_log = self.logger.stop()
            if saved_log is not None:
                print(f"[LOG] Closed telemetry log ({self.logger.row_count} rows): {saved_log}")
            hands.close()
            cap.release()
            cv.destroyAllWindows()
            self.udp.close()

        return 0


# =============================================================================
# 9. SELF-TEST SUITE (HEADLESS VERIFICATION)
# =============================================================================
def run_self_test() -> int:
    print("Running Stage 2 MediaPipe Front-End self-tests...")

    # 1. Verify 9-byte binary packet packing (<IfB)
    pkt = UDPTwinLink.pack_binary_command(seq_id=42, target_deg=180.5, mode_flag=MODE_TRACK)
    assert len(pkt) == 9, f"Expected 9-byte packet, got {len(pkt)}"
    seq_u, deg_u, mode_u = CMD_STRUCT.unpack(pkt)
    assert seq_u == 42 and abs(deg_u - 180.5) < 1e-4 and mode_u == MODE_TRACK

    # 2. Verify 2-point calibration & scale-invariant linear mapping + clamping
    cal = TwoPointCalibrator(
        bounds_by_mode={"pinch_3d": {"open_val": 1.20, "closed_val": 0.20}},
        theta_open_deg=0.0,
        theta_max_deg=360.0,
        duration_s=1.0,
    )
    _, deg_open = cal.map_to_angle(1.20, "pinch_3d")
    _, deg_mid = cal.map_to_angle(0.70, "pinch_3d")
    _, deg_closed = cal.map_to_angle(0.20, "pinch_3d")
    _, deg_over_open = cal.map_to_angle(1.80, "pinch_3d")
    _, deg_over_closed = cal.map_to_angle(0.02, "pinch_3d")
    assert abs(deg_open - 0.0) < 1e-6
    assert abs(deg_mid - 180.0) < 1e-6
    assert abs(deg_closed - 360.0) < 1e-6
    assert deg_over_open == 0.0 and deg_over_closed == 360.0

    # Timed median calibration capture
    cal.start_capture("open_val", "pinch_3d", now=10.0)
    done, _ = cal.feed_sample(1.10, "pinch_3d", now=10.4)
    assert not done
    done, _ = cal.feed_sample(1.12, "pinch_3d", now=11.1)
    assert done and abs(cal.bounds["pinch_3d"]["open_val"] - 1.11) < 1e-6

    # 3. Verify One-Euro Filter jitter suppression vs rapid motion tracking
    rng = np.random.default_rng(7)
    oef = OneEuroFilter(min_cutoff=1.0, beta=2.5, d_cutoff=1.5)
    raw_stationary = [0.5 + float(rng.normal(0.0, 0.02)) for _ in range(90)]
    flt_stationary = [oef.filter(val, t=i / 30.0) for i, val in enumerate(raw_stationary)]
    raw_std = float(np.std(raw_stationary[20:]))
    flt_std = float(np.std(flt_stationary[20:]))
    assert flt_std < 0.50 * raw_std, f"Expected strong static jitter suppression ({flt_std:.4f} vs {raw_std:.4f})"

    # Rapid 30 FPS closing ramp (0.5 -> 1.0 over 5 frames = 167 ms) should open cutoff > 6 Hz
    for step_idx in range(1, 6):
        oef.filter(0.5 + 0.1 * step_idx, t=(89 + step_idx) / 30.0)
    assert oef.last_cutoff_hz > 6.0, f"Expected adaptive cutoff > 6 Hz on fast motion, got {oef.last_cutoff_hz:.2f}"

    # 4. Verify telemetry packet parsing (16B binary, 21B binary, & ASCII) + RTT computation
    tx_rx = UDPTwinLink("127.0.0.1", udp_port=4210, local_bind_port=0)
    t0 = time.perf_counter()
    tx_rx._sent_times[7] = t0
    parsed_bin = tx_rx._parse_telemetry_payload(TEL_STRUCT_16.pack(7, 123.4, 0.42, 1.85), t0 + 0.012)
    assert parsed_bin is not None
    assert parsed_bin.echo_seq_id == 7
    assert abs(parsed_bin.actual_deg - 123.4) < 1e-3
    assert abs(parsed_bin.udp_rtt_ms - 12.0) < 1e-2

    parsed_21 = tx_rx._parse_telemetry_payload(TEL_STRUCT_21.pack(7, 90.0, 0.65, 2.10, 5432.0, 1), t0 + 0.018)
    assert parsed_21 is not None and parsed_21.contact_state == 1 and abs(parsed_21.udp_rtt_ms - 18.0) < 1e-2

    parsed_ascii = tx_rx._parse_telemetry_payload(b"TEL,7,88.5,0.31,1.10\n", t0 + 0.015)
    tx_rx.close()
    assert parsed_ascii is not None and abs(parsed_ascii.actual_deg - 88.5) < 1e-3

    print("All self-tests passed!")
    return 0


# =============================================================================
# 10. CLI ENTRYPOINT
# =============================================================================
def parse_args() -> argparse.Namespace:
    default_cfg_path = Path(__file__).resolve().parent / "vision_config.yaml"
    parser = argparse.ArgumentParser(
        description="Stage 2 MediaPipe Teleoperation Front-End (Scale-Invariant + One-Euro + Binary UDP)"
    )
    parser.add_argument("--config", type=Path, default=default_cfg_path, help="Path to vision_config.yaml")
    parser.add_argument("--ip", type=str, default=None, help="Override ESP32 IPv4 address")
    parser.add_argument("--port", type=int, default=None, help="Override ESP32 UDP port (default: 4210)")
    parser.add_argument("--camera", type=int, default=None, help="Override OpenCV camera index (default: 0)")
    parser.add_argument("--feature", choices=FEATURE_MODES, default=None, help="Initial invariant feature mode")
    parser.add_argument("--theta-open", type=float, default=None, help="Motor angle at OPEN pose (deg)")
    parser.add_argument("--theta-max", type=float, default=None, help="Motor angle at CLOSED pose (deg)")
    parser.add_argument("--protocol", choices=("binary", "ascii"), default=None, help="UDP packet encoding")
    parser.add_argument("--no-filter", action="store_true", help="Start with One-Euro filter disabled")
    parser.add_argument("--dry-run", action="store_true", help="Start with UDP transmission paused")
    parser.add_argument("--log", action="store_true", help="Start CSV telemetry logging immediately")
    parser.add_argument("--log-dir", type=str, default=None, help="Override CSV output folder")
    parser.add_argument("--self-test", action="store_true", help="Run headless unit tests and exit")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.self_test:
        return run_self_test()

    cfg = load_config(args.config)

    if args.ip is not None:
        cfg["network"]["esp32_ip"] = args.ip
    if args.port is not None:
        cfg["network"]["udp_port"] = args.port
    if args.camera is not None:
        cfg["camera"]["device_index"] = args.camera
    if args.feature is not None:
        cfg["mapping"]["feature_mode"] = args.feature
    if args.theta_open is not None:
        cfg["mapping"]["theta_open_deg"] = args.theta_open
    if args.theta_max is not None:
        cfg["mapping"]["theta_max_deg"] = args.theta_max
    if args.protocol is not None:
        cfg["network"]["protocol"] = args.protocol
    if args.no_filter:
        cfg["filter"]["enabled"] = False
    if args.dry_run:
        cfg["network"]["tx_enabled_on_start"] = False
    if args.log:
        cfg["logging"]["auto_start"] = True
    if args.log_dir is not None:
        cfg["logging"]["log_dir"] = args.log_dir

    app = MediaPipeTeleopFrontend(cfg=cfg, config_path=args.config)
    return app.run()


if __name__ == "__main__":
    sys.exit(main())
