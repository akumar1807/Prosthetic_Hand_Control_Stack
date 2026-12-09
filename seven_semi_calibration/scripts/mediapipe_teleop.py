#!/usr/bin/env python3
"""
Closed-loop MediaPipe teleoperation with 7Semi MLX90393 whiffletree pose feedback
and contact-aware compliant grasping for the ESP32 prosthetic hand.

All parameters are loaded from a YAML config file (default: scripts/mediapipe_teleop.yaml),
with optional CLI flags to override frequently changed settings on the fly.

Built on top of the existing ESP32 TELEOP serial protocol (src/main.cpp):
  - Streams Encoder (deg, mm), 7Semi (Bx, By, Bz, |B|), and ACS712 Current at 50 Hz
  - Sends target motor angle commands via 'a,<deg>'
  - Zero firmware changes required.

Controls (focus the OpenCV webcam window):
  Space     Toggle Active Teleoperation (starts PAUSED for safety)
  O         Calibrate OPEN hand pose (maps to 0.0 mm)
  C         Calibrate CLOSED/PINCH hand pose (maps to max_stroke_mm)
  S         Save calibrated r_open & r_closed back into the YAML config file
  F         Toggle Outer Hall Closed-Loop vs Pure Feedforward (for A/B testing)
  Z         Zero ESP32 encoder & target angle at current shaft position ('zt')
  H         Move safely back to 0.0 deg ('a,0.00') and pause teleop
  X         Emergency stop ('x' -> PWM = 0) and pause teleop
  Q / Esc   Safe quit (stops motor, saves CSV + summary plot)

Dependencies:
  pip install pyserial pyyaml numpy opencv-python mediapipe matplotlib

Usage:
  python scripts/mediapipe_teleop.py
  python scripts/mediapipe_teleop.py --config scripts/mediapipe_teleop.yaml --port COM3
"""

import argparse
import copy
import csv
import math
import os
import re
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from typing import Any, Optional

import cv2
import mediapipe as mp
import numpy as np
import yaml

DEFAULT_CONFIG_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "mediapipe_teleop.yaml"
)

DEFAULT_CONFIG: dict[str, dict[str, Any]] = {
    "serial": {
        "port": None,
        "baud": 115200,
        "rate_hz": 50.0,
        "startup_wait_s": 1.5,
        "tx_max_hz": 30.0,
        "tx_deadband_deg": 0.25,
    },
    "kinematics": {
        "deg_per_mm": 12.7324,
        "auto_refine_deg_per_mm": True,
    },
    "camera_mediapipe": {
        "cam_index": 0,
        "flip_horizontal": True,
        "max_num_hands": 1,
        "model_complexity": 1,
        "min_detection_confidence": 0.70,
        "min_tracking_confidence": 0.50,
        "r_open": 1.15,
        "r_closed": 0.15,
    },
    "one_euro_filter": {
        "min_cutoff": 1.0,
        "beta": 0.15,
        "d_cutoff": 1.0,
        "smooth_landmarks": True,
        "landmark_min_cutoff": 1.0,
        "landmark_beta": 2.5,
    },
    "hall_calibration": {
        "A_mT": 10.816874,
        "w_mm": 20.546024,
        "m": 2.922196,
        "x1_fwd_mm": -5.180421,
        "x1_rev_mm": -6.234668,
        "B0_mT": -0.065395,
        "min_signal_mT": 0.03,
        "max_travel_mm": 42.0,
        "jump_mm": 5.0,
    },
    "hall_ema_filter": {
        "alpha": 0.20,
        "alpha_max": 0.85,
        "adapt_span_mT": 0.05,
    },
    "controller": {
        "closed_loop_enabled": True,
        "max_stroke_mm": 40.0,
        "max_vel_mm_s": 80.0,
        "kp_w": 0.35,
        "ki_w": 0.80,
        "i_limit_mm": 3.0,
        "deadband_mm": 0.10,
        "min_by_closed_loop_mT": 0.05,
        "closing_intent_margin_mm": 0.30,
        "contact_deflection_mm": 1.8,
        "contact_current_A": 0.25,
        "contact_debounce_ticks": 3,
        "virtual_stiffness": 0.50,
        "max_comp_mm": 4.0,
        "release_hyst_mm": 0.6,
    },
    "logging": {
        "enabled": True,
        "outdir": "calibration_data",
    },
}


def load_yaml_config(config_path: str) -> dict[str, dict[str, Any]]:
    """Load YAML configuration merged cleanly over DEFAULT_CONFIG."""
    cfg = copy.deepcopy(DEFAULT_CONFIG)
    if not os.path.exists(config_path):
        print(f"[CONFIG] YAML not found at '{config_path}'; using built-in defaults.")
        return cfg

    with open(config_path, "r", encoding="utf-8") as f:
        loaded = yaml.safe_load(f) or {}

    if not isinstance(loaded, dict):
        raise ValueError(f"Expected top-level mapping in YAML config: {config_path}")

    for section, values in loaded.items():
        if section in cfg and isinstance(values, dict):
            for key, val in values.items():
                if key in cfg[section]:
                    cfg[section][key] = val
                else:
                    print(f"[CONFIG WARN] Unknown key '{section}.{key}' in {config_path} (ignored)")
        else:
            print(f"[CONFIG WARN] Unknown section '{section}' in {config_path} (ignored)")

    print(f"[CONFIG] Loaded parameters from {config_path}")
    return cfg


def save_hand_ratios_to_yaml(config_path: str, r_open: float, r_closed: float) -> None:
    """Update r_open and r_closed in-place inside the YAML file while preserving comments."""
    if os.path.exists(config_path):
        with open(config_path, "r", encoding="utf-8") as f:
            text = f.read()
        text_new, n1 = re.subn(
            r"(^\s*r_open\s*:\s*)[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?",
            rf"\g<1>{r_open:.4f}",
            text,
            count=1,
            flags=re.MULTILINE,
        )
        text_new, n2 = re.subn(
            r"(^\s*r_closed\s*:\s*)[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?",
            rf"\g<1>{r_closed:.4f}",
            text_new,
            count=1,
            flags=re.MULTILINE,
        )
        if n1 == 1 and n2 == 1:
            with open(config_path, "w", encoding="utf-8") as f:
                f.write(text_new)
            print(f"[CONFIG] Saved r_open={r_open:.4f}, r_closed={r_closed:.4f} -> {config_path}")
            return

    # Fallback if file didn't exist or lacked those keys
    cfg = load_yaml_config(config_path)
    cfg["camera_mediapipe"]["r_open"] = round(float(r_open), 4)
    cfg["camera_mediapipe"]["r_closed"] = round(float(r_closed), 4)
    with open(config_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    print(f"[CONFIG] Wrote config with r_open={r_open:.4f}, r_closed={r_closed:.4f} -> {config_path}")


# =============================================================================
# 1. ESP32 TELEMETRY SCHEMA & 7SEMI CALIBRATION (MATCHES teleop_motor.py)
# =============================================================================
TEL_FIELDS = [
    "esp_ms",
    "counts",
    "target_deg",
    "actual_deg",
    "encoder_mm",
    "vel_deg_s",
    "current_A",
    "pwm",
    "Bx_mT",
    "By_mT",
    "Bz_mT",
    "Bmag_mT",
    "temp_C",
    "saturated",
    "coast",
]

CSV_COLUMNS = [
    "host_time_s",
    *TEL_FIELDS,
    "hall_travel_mm",
    "hall_travel_ema_mm",
    "delta_x_comp_mm",
    "By_ema_mT",
    "mp_raw_u",
    "mp_filt_u",
    "x_des_mm",
    "x_slew_mm",
    "x_cmd_mm",
    "cmd_target_deg",
    "ctrl_state",
    "closed_loop",
]


@dataclass(frozen=True)
class HallCalibration:
    """
    7Semi MLX90393 By (mT) -> linear displacement (mm) calibration.
    Refitted to calib_20261209_144436.csv (0..40 mm step-and-hold, 0.156 mm RMSE):

        By(x) = B0 - A / [1 + ((x - x1_eff) / w)^2] ^ m
    """
    A_mT: float = 10.816874
    w_mm: float = 20.546024
    m: float = 2.922196
    x1_fwd_mm: float = -5.180421
    x1_rev_mm: float = -6.234668
    B0_mT: float = -0.065395         # Ambient/background magnetic bias (~ -65.4 uT)
    min_signal_mT: float = 0.03      # Clamp on (B0 - By) to prevent blow-up near asymptote
    max_travel_mm: float = 42.0      # Safe upper bound for 40 mm stroke
    jump_mm: float = 5.0             # Encoder step larger than this is treated as re-zero


class HallTravelModel:
    """Inverse dipole + B0 model with encoder-driven backlash play operator."""

    def __init__(self, cal: HallCalibration = HallCalibration()):
        self.cal = cal
        self.x1_eff = 0.5 * (cal.x1_fwd_mm + cal.x1_rev_mm)
        self._last_enc_mm: Optional[float] = None

    def update_encoder(self, enc_mm: float) -> None:
        if self._last_enc_mm is not None:
            delta = enc_mm - self._last_enc_mm
            if abs(delta) <= self.cal.jump_mm:
                self.x1_eff = min(
                    self.cal.x1_fwd_mm, max(self.cal.x1_rev_mm, self.x1_eff + delta)
                )
        self._last_enc_mm = enc_mm

    def estimate(self, by_mT: float) -> float:
        c = self.cal
        b_sig = max(c.B0_mT - by_mT, c.min_signal_mT)
        ratio = (c.A_mT / b_sig) ** (1.0 / c.m) - 1.0
        x = self.x1_eff + c.w_mm * math.sqrt(max(ratio, 0.0))
        return min(x, c.max_travel_mm)


# =============================================================================
# 2. ONE-EURO (1€) FILTER FOR LOW-JITTER, LOW-LAG MEDIAPIPE TRACKING
# =============================================================================
class OneEuroFilter:
    """Adaptive low-pass filter: heavy smoothing at rest, low lag during fast motion."""

    def __init__(self, min_cutoff: float = 1.2, beta: float = 0.08, d_cutoff: float = 1.0):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self._x_prev: Optional[float] = None
        self._dx_prev: float = 0.0
        self._t_prev: Optional[float] = None

    @staticmethod
    def _alpha(cutoff: float, dt: float) -> float:
        tau = 1.0 / (2.0 * math.pi * max(cutoff, 1e-4))
        return 1.0 / (1.0 + tau / max(dt, 1e-4))

    def reset(self) -> None:
        self._x_prev = None
        self._dx_prev = 0.0
        self._t_prev = None

    def filter(self, x: float, t: float) -> float:
        if self._t_prev is None or self._x_prev is None:
            self._x_prev = x
            self._t_prev = t
            return x

        dt = max(t - self._t_prev, 1e-4)
        dx = (x - self._x_prev) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * self._dx_prev

        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(cutoff, dt)
        x_hat = a * x + (1.0 - a) * self._x_prev

        self._x_prev = x_hat
        self._dx_prev = dx_hat
        self._t_prev = t
        return x_hat


class HandLandmarkOneEuroFilter:
    """Bank of 1€ filters across all 21 MediaPipe 3D hand landmarks (x, y, z)."""

    NUM_LANDMARKS = 21

    def __init__(self, min_cutoff: float = 1.0, beta: float = 2.5, d_cutoff: float = 1.0):
        self._filters = [
            (
                OneEuroFilter(min_cutoff=min_cutoff, beta=beta, d_cutoff=d_cutoff),
                OneEuroFilter(min_cutoff=min_cutoff, beta=beta, d_cutoff=d_cutoff),
                OneEuroFilter(min_cutoff=min_cutoff, beta=beta, d_cutoff=d_cutoff),
            )
            for _ in range(self.NUM_LANDMARKS)
        ]

    def reset(self) -> None:
        for fx, fy, fz in self._filters:
            fx.reset()
            fy.reset()
            fz.reset()

    def filter_inplace(self, hand_landmarks: Any, t: float) -> None:
        for i, pt in enumerate(hand_landmarks.landmark):
            if i >= self.NUM_LANDMARKS:
                break
            fx, fy, fz = self._filters[i]
            pt.x = fx.filter(pt.x, t)
            pt.y = fy.filter(pt.y, t)
            pt.z = fz.filter(pt.z, t)


# =============================================================================
# 3. TELEMETRY STORE & SERIAL HELPERS
# =============================================================================
@dataclass
class TeleopSample:
    host_time_s: float
    esp_ms: int
    counts: int
    target_deg: float
    actual_deg: float
    encoder_mm: float
    vel_deg_s: float
    current_A: float
    pwm: int
    bx_mT: float
    by_mT: float
    bz_mT: float
    bmag_mT: float
    temp_C: float
    saturated: int
    coast: int
    by_ema_mT: float
    hall_travel_mm: float
    hall_travel_ema_mm: float
    delta_x_comp_mm: float


class TelemetryStore:
    def __init__(
        self,
        alpha: float = 0.2,
        alpha_max: float = 0.85,
        adapt_span_mT: float = 0.05,
        hall_cal: Optional[HallCalibration] = None,
    ):
        self.alpha = alpha
        self.alpha_max = max(alpha, alpha_max)
        self.adapt_span_mT = max(adapt_span_mT, 1e-4)
        self.lock = threading.Lock()
        self.latest: Optional[TeleopSample] = None
        self._by_ema: Optional[float] = None
        self.hall_model = HallTravelModel(hall_cal or HallCalibration())
        self.inferred_deg_per_mm: Optional[float] = None

    def _adaptive_ema(self, prev: Optional[float], raw_val: float) -> float:
        if prev is None:
            return raw_val
        frac = min(abs(raw_val - prev) / self.adapt_span_mT, 1.0)
        a = self.alpha + (self.alpha_max - self.alpha) * frac
        return a * raw_val + (1.0 - a) * prev

    def add(self, t_host: float, row: dict) -> TeleopSample:
        by = float(row["By_mT"])
        enc_mm = float(row["encoder_mm"])
        act_deg = float(row["actual_deg"])

        with self.lock:
            self._by_ema = self._adaptive_ema(self._by_ema, by)
            self.hall_model.update_encoder(enc_mm)
            hall_mm = self.hall_model.estimate(by)
            hall_ema_mm = self.hall_model.estimate(self._by_ema)
            # Positive delta_x_comp_mm means motor advanced further than whiffletree (elastic lag/contact)
            delta_x = enc_mm - hall_ema_mm

            if abs(enc_mm) >= 1.0:
                self.inferred_deg_per_mm = act_deg / enc_mm

            sample = TeleopSample(
                host_time_s=t_host,
                esp_ms=int(float(row["esp_ms"])),
                counts=int(float(row["counts"])),
                target_deg=float(row["target_deg"]),
                actual_deg=act_deg,
                encoder_mm=enc_mm,
                vel_deg_s=float(row["vel_deg_s"]),
                current_A=float(row["current_A"]),
                pwm=int(float(row["pwm"])),
                bx_mT=float(row["Bx_mT"]),
                by_mT=by,
                bz_mT=float(row["Bz_mT"]),
                bmag_mT=float(row["Bmag_mT"]),
                temp_C=float(row["temp_C"]),
                saturated=int(float(row["saturated"])),
                coast=int(float(row["coast"])),
                by_ema_mT=self._by_ema,
                hall_travel_mm=hall_mm,
                hall_travel_ema_mm=hall_ema_mm,
                delta_x_comp_mm=delta_x,
            )
            self.latest = sample
            return sample

    def get_latest(self) -> Optional[TeleopSample]:
        with self.lock:
            return self.latest


def auto_detect_serial_port() -> Optional[str]:
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    ports = list(list_ports.comports())
    if not ports:
        return None
    usb_kw = ("cp210", "ch340", "ch910", "ftdi", "usb", "uart", "silicon labs", "esp32")
    usb_ports = [
        p for p in ports
        if any(k in (p.description or "").lower() or k in (p.manufacturer or "").lower() for k in usb_kw)
    ]
    if len(usb_ports) == 1:
        return usb_ports[0].device
    if len(ports) == 1:
        return ports[0].device
    return None


def parse_tel_line(line: str) -> Optional[dict]:
    parts = line.split(",")[1:]
    if len(parts) != len(TEL_FIELDS):
        return None
    return dict(zip(TEL_FIELDS, parts))


# =============================================================================
# 4. OUTER WHIFFLETREE PI + CONTACT STATE MACHINE CONTROLLER
# =============================================================================
class WhiffletreeTeleopController:
    """
    Outer control loop in millimeters:
      - FREE_TRACK:    x_cmd = x_slew + Kp_w * e_w + Ki_w * integral(e_w)
      - LOW_FIELD_FF:  freezes outer PI when |By| < min_by_closed_loop_mT or saturated
      - CONTACT_GRASP: latches x_contact and applies a bounded virtual-spring compression
    """

    def __init__(
        self,
        closed_loop_enabled: bool = True,
        max_stroke_mm: float = 40.0,
        max_vel_mm_s: float = 80.0,
        kp_w: float = 0.35,
        ki_w: float = 0.80,
        i_limit_mm: float = 3.0,
        deadband_mm: float = 0.10,
        min_by_closed_loop_mT: float = 0.05,
        b0_mT: float = -0.065395,
        closing_intent_margin_mm: float = 0.30,
        contact_deflection_mm: float = 1.8,
        contact_current_A: float = 0.25,
        contact_debounce_ticks: int = 3,
        virtual_stiffness: float = 0.50,
        max_comp_mm: float = 4.0,
        release_hyst_mm: float = 0.6,
    ):
        self.max_stroke_mm = max_stroke_mm
        self.max_vel_mm_s = max_vel_mm_s
        self.kp_w = kp_w
        self.ki_w = ki_w
        self.i_limit_mm = i_limit_mm
        self.deadband_mm = deadband_mm
        self.min_by_closed_loop_mT = min_by_closed_loop_mT
        self.b0_mT = b0_mT
        self.closing_intent_margin_mm = closing_intent_margin_mm
        self.contact_deflection_mm = contact_deflection_mm
        self.contact_current_A = contact_current_A
        self.contact_debounce_ticks = contact_debounce_ticks
        self.virtual_stiffness = virtual_stiffness
        self.max_comp_mm = max_comp_mm
        self.release_hyst_mm = release_hyst_mm

        self.closed_loop_enabled = closed_loop_enabled
        self.state = "PAUSED"
        self.x_slew_mm = 0.0
        self.i_term_mm = 0.0
        self.in_contact = False
        self.x_contact_mm = 0.0
        self._contact_counter = 0

    def reset(self, current_x_mm: float = 0.0) -> None:
        self.x_slew_mm = max(0.0, min(self.max_stroke_mm, current_x_mm))
        self.i_term_mm = 0.0
        self.in_contact = False
        self.x_contact_mm = 0.0
        self._contact_counter = 0

    def step(
        self,
        x_des_mm: float,
        sample: TeleopSample,
        dt: float,
        hand_visible: bool,
    ) -> tuple[float, float, str]:
        """Returns (x_slew_mm, x_cmd_mm, state_label)."""
        dt = max(1e-3, min(dt, 0.2))

        if not hand_visible:
            # Hold current slew target cleanly when hand leaves webcam view
            self.state = "HAND_LOST_HOLD"
            x_target = self.x_slew_mm
        else:
            x_clamped = max(0.0, min(self.max_stroke_mm, x_des_mm))
            max_step = self.max_vel_mm_s * dt
            diff = x_clamped - self.x_slew_mm
            if abs(diff) > max_step:
                self.x_slew_mm += math.copysign(max_step, diff)
            else:
                self.x_slew_mm = x_clamped
            x_target = self.x_slew_mm

        x_hall = sample.hall_travel_ema_mm
        delta_x = sample.delta_x_comp_mm
        b_sig = self.b0_mT - sample.by_ema_mT
        low_field = (sample.saturated != 0) or (b_sig < self.min_by_closed_loop_mT)

        # --- Contact detection & release logic ---
        if not self.in_contact:
            closing_intent = x_target > (x_hall + self.closing_intent_margin_mm)
            contact_cond = (
                (not low_field)
                and closing_intent
                and (delta_x >= self.contact_deflection_mm)
                and (abs(sample.current_A) >= self.contact_current_A)
            )
            if contact_cond:
                self._contact_counter += 1
                if self._contact_counter >= self.contact_debounce_ticks:
                    self.in_contact = True
                    self.x_contact_mm = max(0.0, min(self.max_stroke_mm, x_hall))
                    self._contact_counter = 0
            else:
                self._contact_counter = 0
        else:
            if x_target < (self.x_contact_mm - self.release_hyst_mm):
                self.in_contact = False
                self.i_term_mm = 0.0

        # --- Compute commanded travel (mm) ---
        if self.in_contact:
            extra_close = max(0.0, x_target - self.x_contact_mm)
            comp_des = min(self.virtual_stiffness * extra_close, self.max_comp_mm)
            x_cmd_mm = max(0.0, min(self.max_stroke_mm, self.x_contact_mm + comp_des))
            self.state = "CONTACT_GRASP"
        elif (not self.closed_loop_enabled) or low_field:
            # Pure feedforward fallback (far end of travel or A/B test mode)
            x_cmd_mm = x_target
            self.state = "LOW_FIELD_FF" if (self.closed_loop_enabled and low_field) else "FEEDFORWARD"
        else:
            e_w = x_target - x_hall
            if abs(e_w) < self.deadband_mm:
                e_w = 0.0
            self.i_term_mm = max(
                -self.i_limit_mm, min(self.i_limit_mm, self.i_term_mm + self.ki_w * e_w * dt)
            )
            x_cmd_mm = max(0.0, min(self.max_stroke_mm, x_target + self.kp_w * e_w + self.i_term_mm))
            if hand_visible:
                self.state = "FREE_TRACK"

        return self.x_slew_mm, x_cmd_mm, self.state


# =============================================================================
# 5. MAIN APPLICATION LOOP
# =============================================================================
def save_summary_plot(csv_path: str) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return

    t, x_des, x_hall, x_enc, delta_x, cur = [], [], [], [], [], []
    with open(csv_path, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                t.append(float(row["host_time_s"]))
                x_des.append(float(row["x_slew_mm"]))
                x_hall.append(float(row["hall_travel_ema_mm"]))
                x_enc.append(float(row["encoder_mm"]))
                delta_x.append(float(row["delta_x_comp_mm"]))
                cur.append(float(row["current_A"]))
            except (KeyError, ValueError):
                continue

    if len(t) < 5:
        return

    t_arr = np.array(t)
    x_des_arr = np.array(x_des)
    x_hall_arr = np.array(x_hall)
    x_enc_arr = np.array(x_enc)
    rmse = float(np.sqrt(np.mean((x_des_arr - x_hall_arr) ** 2)))

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
    ax1.plot(t_arr, x_des_arr, "k--", lw=1.6, label="MediaPipe Target (mm)")
    ax1.plot(t_arr, x_hall_arr, color="tab:blue", lw=1.8, label="7Semi Whiffletree EMA (mm)")
    ax1.plot(t_arr, x_enc_arr, color="tab:gray", lw=1.1, alpha=0.7, label="Encoder Travel (mm)")
    ax1.set_ylabel("Travel (mm)")
    ax1.set_title(f"MediaPipe Closed-Loop Whiffletree Teleoperation (Overall RMSE: {rmse:.2f} mm)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", ncol=3, fontsize=8)

    ax2.plot(t_arr, delta_x, color="tab:purple", lw=1.6, label="Elastic Lag: Enc - 7Semi (mm)")
    ax2.axhline(0.0, color="gray", ls="--", lw=0.8)
    ax2.set_ylabel("Deflection (mm)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper left", fontsize=8)

    ax3.plot(t_arr, cur, color="tab:orange", lw=1.6, label="ACS712 Current (A)")
    ax3.axhline(0.0, color="gray", ls="--", lw=0.8)
    ax3.set_ylabel("Current (A)")
    ax3.set_xlabel("Time (s)")
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="upper left", fontsize=8)

    fig.tight_layout()
    png_path = os.path.splitext(csv_path)[0] + "_plot.png"
    fig.savefig(png_path, dpi=150)
    plt.close(fig)
    print(f"[SAVED] Summary plot -> {png_path} (RMSE = {rmse:.2f} mm)")


def apply_cli_overrides(cfg: dict[str, dict[str, Any]], args: argparse.Namespace) -> None:
    """Apply any explicitly supplied CLI flags over the YAML config dictionary."""
    if args.port is not None:
        cfg["serial"]["port"] = args.port
    if args.baud is not None:
        cfg["serial"]["baud"] = args.baud
    if args.rate_hz is not None:
        cfg["serial"]["rate_hz"] = args.rate_hz
    if args.cam is not None:
        cfg["camera_mediapipe"]["cam_index"] = args.cam
    if args.deg_per_mm is not None:
        cfg["kinematics"]["deg_per_mm"] = args.deg_per_mm
    if args.max_mm is not None:
        cfg["controller"]["max_stroke_mm"] = args.max_mm
    if args.max_vel is not None:
        cfg["controller"]["max_vel_mm_s"] = args.max_vel
    if args.kp_w is not None:
        cfg["controller"]["kp_w"] = args.kp_w
    if args.ki_w is not None:
        cfg["controller"]["ki_w"] = args.ki_w
    if args.contact_mm is not None:
        cfg["controller"]["contact_deflection_mm"] = args.contact_mm
    if args.contact_amps is not None:
        cfg["controller"]["contact_current_A"] = args.contact_amps
    if args.outdir is not None:
        cfg["logging"]["outdir"] = args.outdir
    if args.no_log:
        cfg["logging"]["enabled"] = False


def main() -> None:
    parser = argparse.ArgumentParser(
        description="MediaPipe Closed-Loop Whiffletree Teleoperation (configured via YAML)"
    )
    parser.add_argument(
        "--config",
        default=DEFAULT_CONFIG_PATH,
        help=f"Path to YAML config file (default: {DEFAULT_CONFIG_PATH})",
    )
    parser.add_argument(
        "--dump-config",
        metavar="PATH",
        help="Write the effective merged configuration to PATH as YAML and exit",
    )
    parser.add_argument("--port", default=None, help="Override serial.port (e.g., COM3)")
    parser.add_argument("--baud", type=int, default=None, help="Override serial.baud")
    parser.add_argument("--cam", type=int, default=None, help="Override camera_mediapipe.cam_index")
    parser.add_argument("--deg-per-mm", type=float, default=None, help="Override kinematics.deg_per_mm")
    parser.add_argument("--max-mm", type=float, default=None, help="Override controller.max_stroke_mm")
    parser.add_argument("--max-vel", type=float, default=None, help="Override controller.max_vel_mm_s")
    parser.add_argument("--kp-w", type=float, default=None, help="Override controller.kp_w")
    parser.add_argument("--ki-w", type=float, default=None, help="Override controller.ki_w")
    parser.add_argument("--contact-mm", type=float, default=None, help="Override controller.contact_deflection_mm")
    parser.add_argument("--contact-amps", type=float, default=None, help="Override controller.contact_current_A")
    parser.add_argument("--rate-hz", type=float, default=None, help="Override serial.rate_hz")
    parser.add_argument("--outdir", default=None, help="Override logging.outdir")
    parser.add_argument("--no-log", action="store_true", help="Disable CSV logging for this session")
    args = parser.parse_args()

    cfg = load_yaml_config(args.config)
    apply_cli_overrides(cfg, args)

    if args.dump_config:
        with open(args.dump_config, "w", encoding="utf-8") as f:
            yaml.safe_dump(cfg, f, sort_keys=False)
        print(f"[CONFIG] Dumped effective configuration -> {args.dump_config}")
        return

    try:
        import serial
    except ImportError:
        print("[ERROR] pyserial not installed. Run: pip install pyserial")
        sys.exit(1)

    ser_cfg = cfg["serial"]
    kin_cfg = cfg["kinematics"]
    cam_cfg = cfg["camera_mediapipe"]
    euro_cfg = cfg["one_euro_filter"]
    hcal_cfg = cfg["hall_calibration"]
    hema_cfg = cfg["hall_ema_filter"]
    ctrl_cfg = cfg["controller"]
    log_cfg = cfg["logging"]

    port = ser_cfg["port"] or auto_detect_serial_port()
    if not port:
        print("[ERROR] Could not auto-detect ESP32 port. Set 'serial.port' in YAML or pass --port COMx.")
        sys.exit(1)

    # Open serial connection
    baud = int(ser_cfg["baud"])
    ser = serial.Serial(port, baud, timeout=0.05)
    print(f"[CONNECTED] {port} @ {baud} baud")

    # Setup CSV logger
    csv_file = None
    writer = None
    csv_path = None
    if bool(log_cfg["enabled"]):
        outdir = str(log_cfg["outdir"])
        os.makedirs(outdir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(outdir, f"mediapipe_teleop_{stamp}.csv")
        csv_file = open(csv_path, "w", newline="", encoding="utf-8")
        writer = csv.writer(csv_file)
        writer.writerow(CSV_COLUMNS)
        print(f"[LOGGING]   {csv_path}")

    hall_cal = HallCalibration(
        A_mT=float(hcal_cfg["A_mT"]),
        w_mm=float(hcal_cfg["w_mm"]),
        m=float(hcal_cfg["m"]),
        x1_fwd_mm=float(hcal_cfg["x1_fwd_mm"]),
        x1_rev_mm=float(hcal_cfg["x1_rev_mm"]),
        B0_mT=float(hcal_cfg["B0_mT"]),
        min_signal_mT=float(hcal_cfg["min_signal_mT"]),
        max_travel_mm=float(hcal_cfg["max_travel_mm"]),
        jump_mm=float(hcal_cfg["jump_mm"]),
    )
    store = TelemetryStore(
        alpha=float(hema_cfg["alpha"]),
        alpha_max=float(hema_cfg["alpha_max"]),
        adapt_span_mT=float(hema_cfg["adapt_span_mT"]),
        hall_cal=hall_cal,
    )
    ctrl = WhiffletreeTeleopController(
        closed_loop_enabled=bool(ctrl_cfg["closed_loop_enabled"]),
        max_stroke_mm=float(ctrl_cfg["max_stroke_mm"]),
        max_vel_mm_s=float(ctrl_cfg["max_vel_mm_s"]),
        kp_w=float(ctrl_cfg["kp_w"]),
        ki_w=float(ctrl_cfg["ki_w"]),
        i_limit_mm=float(ctrl_cfg["i_limit_mm"]),
        deadband_mm=float(ctrl_cfg["deadband_mm"]),
        min_by_closed_loop_mT=float(ctrl_cfg["min_by_closed_loop_mT"]),
        b0_mT=hall_cal.B0_mT,
        closing_intent_margin_mm=float(ctrl_cfg["closing_intent_margin_mm"]),
        contact_deflection_mm=float(ctrl_cfg["contact_deflection_mm"]),
        contact_current_A=float(ctrl_cfg["contact_current_A"]),
        contact_debounce_ticks=int(ctrl_cfg["contact_debounce_ticks"]),
        virtual_stiffness=float(ctrl_cfg["virtual_stiffness"]),
        max_comp_mm=float(ctrl_cfg["max_comp_mm"]),
        release_hyst_mm=float(ctrl_cfg["release_hyst_mm"]),
    )
    euro = OneEuroFilter(
        min_cutoff=float(euro_cfg["min_cutoff"]),
        beta=float(euro_cfg["beta"]),
        d_cutoff=float(euro_cfg["d_cutoff"]),
    )
    smooth_landmarks = bool(euro_cfg["smooth_landmarks"])
    lm_euro = HandLandmarkOneEuroFilter(
        min_cutoff=float(euro_cfg["landmark_min_cutoff"]),
        beta=float(euro_cfg["landmark_beta"]),
        d_cutoff=float(euro_cfg["d_cutoff"]),
    )

    stop_event = threading.Event()
    t0 = time.monotonic()

    def serial_write(cmd: str) -> None:
        try:
            ser.write((cmd + "\n").encode("utf-8"))
        except Exception as exc:
            if not stop_event.is_set():
                print(f"[SERIAL WARN] Write failed: {exc}")

    def reader_loop() -> None:
        while not stop_event.is_set():
            try:
                raw = ser.readline()
            except Exception:
                break
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line.startswith("TEL,"):
                parsed = parse_tel_line(line)
                if parsed is not None:
                    try:
                        store.add(time.monotonic() - t0, parsed)
                    except ValueError:
                        pass

    rx_thread = threading.Thread(target=reader_loop, daemon=True)
    rx_thread.start()

    # Wait for ESP32 startup & ACS712 zero calibration, then start TEL stream
    print("[INIT] Waiting for ESP32 readiness...")
    time.sleep(float(ser_cfg["startup_wait_s"]))
    stream_ms = max(10, min(500, int(round(1000.0 / float(ser_cfg["rate_hz"])))))
    t0 = time.monotonic()
    serial_write(f"tel,{stream_ms}")

    # Open webcam + MediaPipe Hands
    cam_index = int(cam_cfg["cam_index"])
    cap = cv2.VideoCapture(cam_index)
    if not cap.isOpened():
        print(f"[ERROR] Could not open webcam index {cam_index}")
        stop_event.set()
        ser.close()
        sys.exit(1)

    mp_hands = mp.solutions.hands
    mp_draw = mp.solutions.drawing_utils
    hands = mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=int(cam_cfg["max_num_hands"]),
        model_complexity=int(cam_cfg["model_complexity"]),
        min_detection_confidence=float(cam_cfg["min_detection_confidence"]),
        min_tracking_confidence=float(cam_cfg["min_tracking_confidence"]),
    )

    # Vision calibration & kinematics state
    flip_horizontal = bool(cam_cfg["flip_horizontal"])
    r_open = float(cam_cfg["r_open"])
    r_closed = float(cam_cfg["r_closed"])
    max_stroke_mm = float(ctrl_cfg["max_stroke_mm"])
    deg_per_mm = float(kin_cfg["deg_per_mm"])
    auto_refine_deg_per_mm = bool(kin_cfg["auto_refine_deg_per_mm"])
    tx_min_dt = 1.0 / max(float(ser_cfg["tx_max_hz"]), 1.0)
    tx_deadband_deg = float(ser_cfg["tx_deadband_deg"])

    teleop_armed = False
    last_ctrl_t = time.monotonic()
    last_tx_t = 0.0
    last_sent_deg: Optional[float] = None
    last_raw_u = 0.0
    last_filt_u = 0.0
    rows_written = 0

    print("=" * 80)
    print("[READY] Teleoperation starts PAUSED. Focus the webcam window:")
    print("  [Space] Arm/Pause | [O] Cal Open | [C] Cal Closed | [S] Save Cal to YAML")
    print("  [F] CL/FF Toggle  | [Z] Zero     | [H] Home 0°    | [X] E-Stop | [Q] Quit")
    print("=" * 80)

    try:
        while not stop_event.is_set():
            ret, frame = cap.read()
            if not ret:
                time.sleep(0.01)
                continue

            now = time.monotonic()
            dt = now - last_ctrl_t
            last_ctrl_t = now

            if flip_horizontal:
                frame = cv2.flip(frame, 1)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            res = hands.process(rgb)

            hand_visible = False
            current_ratio: Optional[float] = None

            if res.multi_hand_landmarks:
                hand_visible = True
                lm = res.multi_hand_landmarks[0]
                if smooth_landmarks:
                    lm_euro.filter_inplace(lm, now)
                mp_draw.draw_landmarks(frame, lm, mp_hands.HAND_CONNECTIONS)

                p0 = lm.landmark[0]   # Wrist
                p4 = lm.landmark[4]   # Thumb tip
                p8 = lm.landmark[8]   # Index tip
                p9 = lm.landmark[9]   # Middle MCP (rigid palm baseline)

                d_pinch = math.hypot(p4.x - p8.x, p4.y - p8.y)
                d_palm = max(math.hypot(p0.x - p9.x, p0.y - p9.y), 1e-4)
                current_ratio = d_pinch / d_palm

                # Draw pinch visual line
                h, w, _ = frame.shape
                pt4 = (int(p4.x * w), int(p4.y * h))
                pt8 = (int(p8.x * w), int(p8.y * h))
                cv2.line(frame, pt4, pt8, (0, 255, 255), 2)

                denom = max(r_open - r_closed, 0.05)
                raw_u = max(0.0, min(1.0, (r_open - current_ratio) / denom))
                filt_u = max(0.0, min(1.0, euro.filter(raw_u, now)))
                last_raw_u = raw_u
                last_filt_u = filt_u
            else:
                lm_euro.reset()
                euro.reset()

            x_des_mm = last_filt_u * max_stroke_mm
            latest = store.get_latest()

            # Auto-refine deg_per_mm if enabled and ESP32 telemetry has moved >= 1 mm
            if auto_refine_deg_per_mm and store.inferred_deg_per_mm is not None:
                deg_per_mm = store.inferred_deg_per_mm

            x_slew_mm = ctrl.x_slew_mm
            x_cmd_mm = 0.0
            cmd_deg = 0.0
            state_label = "PAUSED"

            if latest is not None:
                if teleop_armed:
                    x_slew_mm, x_cmd_mm, state_label = ctrl.step(x_des_mm, latest, dt, hand_visible)
                    cmd_deg = x_cmd_mm * deg_per_mm

                    if (now - last_tx_t) >= tx_min_dt:
                        if last_sent_deg is None or abs(cmd_deg - last_sent_deg) >= tx_deadband_deg:
                            serial_write(f"a,{cmd_deg:.2f}")
                            last_sent_deg = cmd_deg
                            last_tx_t = now
                else:
                    ctrl.reset(latest.hall_travel_ema_mm)
                    x_slew_mm = latest.hall_travel_ema_mm
                    x_cmd_mm = latest.encoder_mm
                    cmd_deg = latest.target_deg

                # Log telemetry + vision setpoints
                if writer is not None:
                    writer.writerow([
                        f"{latest.host_time_s:.4f}",
                        latest.esp_ms,
                        latest.counts,
                        f"{latest.target_deg:.2f}",
                        f"{latest.actual_deg:.2f}",
                        f"{latest.encoder_mm:.3f}",
                        f"{latest.vel_deg_s:.2f}",
                        f"{latest.current_A:.3f}",
                        latest.pwm,
                        f"{latest.bx_mT:.4f}",
                        f"{latest.by_mT:.4f}",
                        f"{latest.bz_mT:.4f}",
                        f"{latest.bmag_mT:.4f}",
                        f"{latest.temp_C:.2f}",
                        latest.saturated,
                        latest.coast,
                        f"{latest.hall_travel_mm:.4f}",
                        f"{latest.hall_travel_ema_mm:.4f}",
                        f"{latest.delta_x_comp_mm:.4f}",
                        f"{latest.by_ema_mT:.5f}",
                        f"{last_raw_u:.4f}",
                        f"{last_filt_u:.4f}",
                        f"{x_des_mm:.3f}",
                        f"{x_slew_mm:.3f}",
                        f"{x_cmd_mm:.3f}",
                        f"{cmd_deg:.2f}",
                        state_label,
                        1 if ctrl.closed_loop_enabled else 0,
                    ])
                    rows_written += 1
                    if rows_written % 60 == 0 and csv_file is not None:
                        csv_file.flush()

            # --- Draw HUD overlay on webcam frame ---
            color_map = {
                "PAUSED": (0, 165, 255),
                "FREE_TRACK": (0, 220, 0),
                "CONTACT_GRASP": (0, 255, 255),
                "HAND_LOST_HOLD": (0, 128, 255),
                "LOW_FIELD_FF": (255, 200, 0),
                "FEEDFORWARD": (255, 180, 100),
            }
            badge_col = color_map.get(state_label, (255, 255, 255))
            cv2.rectangle(frame, (8, 8), (500, 165), (20, 20, 20), -1)
            cv2.putText(
                frame,
                f"STATE: {state_label}  ({'CL-HALL' if ctrl.closed_loop_enabled else 'PURE-FF'})",
                (18, 34),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                badge_col,
                2,
            )
            cv2.putText(
                frame,
                f"MP Target: {x_des_mm:5.2f} mm (u={last_filt_u:.2f}) | Ratio: {current_ratio or 0.0:.2f}",
                (18, 64),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (230, 230, 230),
                1,
            )
            if latest is not None:
                cv2.putText(
                    frame,
                    f"7Semi: {latest.hall_travel_ema_mm:5.2f} mm | Enc: {latest.encoder_mm:5.2f} mm | Lag: {latest.delta_x_comp_mm:+5.2f} mm",
                    (18, 92),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (100, 220, 255),
                    1,
                )
                cv2.putText(
                    frame,
                    f"By(EMA): {latest.by_ema_mT:+6.3f} mT | I: {latest.current_A:+5.3f} A | Deg/mm: {deg_per_mm:+.2f}",
                    (18, 120),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (200, 255, 150),
                    1,
                )
            cv2.putText(
                frame,
                "[Space] Arm | [O/C] Cal | [S] Save YAML | [F] CL/FF | [Z] Zero | [H] Home | [X] Stop",
                (18, 150),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.40,
                (180, 180, 180),
                1,
            )

            cv2.imshow("MediaPipe Closed-Loop Whiffletree Teleop", frame)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), ord("Q"), 27):
                break
            elif key == ord(" "):
                teleop_armed = not teleop_armed
                if teleop_armed and latest is not None:
                    ctrl.reset(latest.hall_travel_ema_mm)
                    last_sent_deg = None
                    print("[TELEOP] ARMED (active tracking)")
                else:
                    serial_write("v,0")
                    print("[TELEOP] PAUSED (holding current angle)")
            elif key in (ord("o"), ord("O")) and current_ratio is not None:
                r_open = current_ratio
                print(f"[CAL] Open hand ratio set: r_open = {r_open:.4f} (press 'S' to save to YAML)")
            elif key in (ord("c"), ord("C")) and current_ratio is not None:
                r_closed = current_ratio
                print(f"[CAL] Closed hand ratio set: r_closed = {r_closed:.4f} (press 'S' to save to YAML)")
            elif key in (ord("s"), ord("S")):
                save_hand_ratios_to_yaml(args.config, r_open, r_closed)
            elif key in (ord("f"), ord("F")):
                ctrl.closed_loop_enabled = not ctrl.closed_loop_enabled
                ctrl.i_term_mm = 0.0
                print(f"[MODE] Closed-loop Hall feedback = {ctrl.closed_loop_enabled}")
            elif key in (ord("z"), ord("Z")):
                teleop_armed = False
                serial_write("zt")
                ctrl.reset(0.0)
                print("[KEY] Zeroed ESP32 encoder & target ('zt')")
            elif key in (ord("h"), ord("H")):
                teleop_armed = False
                serial_write("a,0.00")
                ctrl.reset(0.0)
                print("[KEY] Returning to 0.00 deg and pausing teleop")
            elif key in (ord("x"), ord("X")):
                teleop_armed = False
                serial_write("x")
                print("[KEY] EMERGENCY STOP sent ('x')")

    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        print("[CLOSING] Stopping motor ('v,0' + 'x')...")
        try:
            ser.write(b"v,0\nx\n")
            ser.flush()
            time.sleep(0.15)
        except Exception:
            pass
        rx_thread.join(timeout=1.0)
        ser.close()
        hands.close()
        cap.release()
        cv2.destroyAllWindows()
        if csv_file is not None:
            csv_file.flush()
            csv_file.close()

    if csv_path and rows_written > 0:
        print(f"[SAVED] CSV ({rows_written} rows) -> {csv_path}")
        save_summary_plot(csv_path)


if __name__ == "__main__":
    main()
