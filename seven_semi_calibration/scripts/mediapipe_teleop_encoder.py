#!/usr/bin/env python3
"""
Encoder-only MediaPipe teleoperation for the ESP32 whiffletree prosthetic hand.

Relies purely on the motor quadrature encoder (and pulley kinematics) to measure
and control whiffletree linear displacement — completely independent of 7Semi
Hall-sensor readings and without automatic contact detection (visual feedback only).

Built on top of the existing ESP32 TELEOP serial protocol (src/main.cpp):
  - Streams Encoder telemetry (counts, deg, mm) and ACS712 Current at 50 Hz
  - Sends target motor angle commands via 'a,<deg>' to the 100 Hz on-board encoder PID
  - Zero firmware changes required.

Controls (focus the OpenCV webcam window):
  Space     Toggle Active Teleoperation (starts PAUSED for safety)
  O         Calibrate OPEN hand pose (maps to 0.0 mm)
  C         Calibrate CLOSED/PINCH hand pose (maps to max_stroke_mm)
  S         Save calibrated r_open & r_closed back into the YAML config file
  Z         Zero ESP32 encoder & target angle at current shaft position ('zt')
  H         Move safely back to 0.0 deg ('a,0.00') and pause teleop
  X         Emergency stop ('x' -> PWM = 0) and pause teleop
  Q / Esc   Safe quit (stops motor, saves optional CSV + summary plot)

Dependencies:
  pip install pyserial pyyaml numpy opencv-python mediapipe matplotlib

Usage:
  python scripts/mediapipe_teleop_encoder.py
  python scripts/mediapipe_teleop_encoder.py --port COM3 --log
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
    os.path.dirname(os.path.abspath(__file__)), "mediapipe_teleop_encoder.yaml"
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
        "r_open": 0.9500,
        "r_closed": 0.1869,
    },
    "one_euro_filter": {
        "min_cutoff": 1.0,
        "beta": 0.15,
        "d_cutoff": 1.0,
        "smooth_landmarks": True,
        "landmark_min_cutoff": 1.0,
        "landmark_beta": 2.5,
    },
    "controller": {
        "max_stroke_mm": 40.0,
        "max_vel_mm_s": 80.0,
    },
    "logging": {
        "enabled": False,
        "outdir": "calibration_data/09_12",
    },
}


def load_yaml_config(config_path: str) -> dict[str, dict[str, Any]]:
    """Load YAML configuration merged cleanly over DEFAULT_CONFIG (ignores any unused Hall keys)."""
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

    cfg = load_yaml_config(config_path)
    cfg["camera_mediapipe"]["r_open"] = round(float(r_open), 4)
    cfg["camera_mediapipe"]["r_closed"] = round(float(r_closed), 4)
    with open(config_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    print(f"[CONFIG] Wrote config with r_open={r_open:.4f}, r_closed={r_closed:.4f} -> {config_path}")


# =============================================================================
# 1. ESP32 TELEMETRY WIRE FORMAT (ONLY ENCODER & MOTOR FIELDS ARE USED)
# =============================================================================
# Raw ESP32 'TEL,' packet layout from src/main.cpp (trailing Hall fields are ignored)
TEL_WIRE_FIELDS = [
    "esp_ms",
    "counts",
    "target_deg",
    "actual_deg",
    "encoder_mm",
    "vel_deg_s",
    "current_A",
    "pwm",
    "_bx",
    "_by",
    "_bz",
    "_bmag",
    "_temp",
    "_sat",
    "coast",
]

CSV_COLUMNS = [
    "host_time_s",
    "esp_ms",
    "counts",
    "target_deg",
    "actual_deg",
    "encoder_mm",
    "vel_deg_s",
    "current_A",
    "pwm",
    "coast",
    "mp_raw_u",
    "mp_filt_u",
    "x_des_mm",
    "x_cmd_mm",
    "cmd_target_deg",
    "tracking_err_mm",
    "ctrl_state",
]


# =============================================================================
# 2. ONE-EURO (1€) FILTERS FOR LOW-JITTER, LOW-LAG MEDIAPIPE TRACKING
# =============================================================================
class OneEuroFilter:
    """Adaptive low-pass filter: heavy smoothing at rest, low lag during fast motion."""

    def __init__(self, min_cutoff: float = 1.0, beta: float = 0.15, d_cutoff: float = 1.0):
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
# 3. ENCODER-ONLY TELEMETRY STORE & SERIAL HELPERS
# =============================================================================
@dataclass
class EncoderSample:
    host_time_s: float
    esp_ms: int
    counts: int
    target_deg: float
    actual_deg: float
    encoder_mm: float
    vel_deg_s: float
    current_A: float
    pwm: int
    coast: int


class EncoderTelemetryStore:
    def __init__(self, initial_deg_per_mm: float = 12.7324, auto_refine: bool = True):
        self.lock = threading.Lock()
        self.latest: Optional[EncoderSample] = None
        self.deg_per_mm = initial_deg_per_mm
        self.auto_refine = auto_refine

    def add(self, t_host: float, row: dict) -> EncoderSample:
        act_deg = float(row["actual_deg"])
        esp_enc_mm = float(row["encoder_mm"])

        with self.lock:
            if self.auto_refine and abs(esp_enc_mm) >= 1.0:
                self.deg_per_mm = act_deg / esp_enc_mm

            # Compute whiffletree displacement purely from motor encoder angle & kinematics
            enc_mm = act_deg / self.deg_per_mm if abs(self.deg_per_mm) > 1e-6 else esp_enc_mm

            sample = EncoderSample(
                host_time_s=t_host,
                esp_ms=int(float(row["esp_ms"])),
                counts=int(float(row["counts"])),
                target_deg=float(row["target_deg"]),
                actual_deg=act_deg,
                encoder_mm=enc_mm,
                vel_deg_s=float(row["vel_deg_s"]),
                current_A=float(row["current_A"]),
                pwm=int(float(row["pwm"])),
                coast=int(float(row["coast"])),
            )
            self.latest = sample
            return sample

    def get_latest_and_scale(self) -> tuple[Optional[EncoderSample], float]:
        with self.lock:
            return self.latest, self.deg_per_mm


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
    if len(parts) != len(TEL_WIRE_FIELDS):
        return None
    return dict(zip(TEL_WIRE_FIELDS, parts))


# =============================================================================
# 4. ENCODER-ONLY SLEW CONTROLLER (NO HALL FEEDBACK, NO CONTACT STATE MACHINE)
# =============================================================================
class EncoderTeleopController:
    """
    Maps MediaPipe desired travel (mm) directly to slew-limited encoder travel (mm):
      - TRACKING:       slew-rate-limited target in [0, max_stroke_mm]
      - HAND_LOST_HOLD: holds last commanded displacement when hand leaves webcam view
    """

    def __init__(self, max_stroke_mm: float = 40.0, max_vel_mm_s: float = 80.0):
        self.max_stroke_mm = max_stroke_mm
        self.max_vel_mm_s = max_vel_mm_s
        self.state = "PAUSED"
        self.x_cmd_mm = 0.0

    def reset(self, current_encoder_mm: float = 0.0) -> None:
        self.x_cmd_mm = max(0.0, min(self.max_stroke_mm, current_encoder_mm))

    def step(self, x_des_mm: float, dt: float, hand_visible: bool) -> tuple[float, str]:
        """Returns (x_cmd_mm, state_label)."""
        dt = max(1e-3, min(dt, 0.2))

        if not hand_visible:
            self.state = "HAND_LOST_HOLD"
            return self.x_cmd_mm, self.state

        x_clamped = max(0.0, min(self.max_stroke_mm, x_des_mm))
        max_step = self.max_vel_mm_s * dt
        diff = x_clamped - self.x_cmd_mm
        if abs(diff) > max_step:
            self.x_cmd_mm += math.copysign(max_step, diff)
        else:
            self.x_cmd_mm = x_clamped

        self.state = "TRACKING"
        return self.x_cmd_mm, self.state


# =============================================================================
# 5. SUMMARY PLOT & MAIN APPLICATION LOOP
# =============================================================================
def save_summary_plot(csv_path: str) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return

    t, x_cmd, x_enc, cur = [], [], [], []
    with open(csv_path, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                t.append(float(row["host_time_s"]))
                x_cmd.append(float(row["x_cmd_mm"]))
                x_enc.append(float(row["encoder_mm"]))
                cur.append(float(row["current_A"]))
            except (KeyError, ValueError):
                continue

    if len(t) < 5:
        return

    t_arr = np.array(t)
    x_cmd_arr = np.array(x_cmd)
    x_enc_arr = np.array(x_enc)
    rmse = float(np.sqrt(np.mean((x_cmd_arr - x_enc_arr) ** 2)))

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(11, 6.5))
    ax1.plot(t_arr, x_cmd_arr, "k--", lw=1.6, label="MediaPipe Commanded Travel (mm)")
    ax1.plot(t_arr, x_enc_arr, color="tab:blue", lw=1.8, label="Encoder Whiffletree Travel (mm)")
    ax1.set_ylabel("Displacement (mm)")
    ax1.set_title(f"MediaPipe Encoder-Only Whiffletree Teleoperation (Tracking RMSE: {rmse:.2f} mm)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", ncol=2, fontsize=8)

    ax2.plot(t_arr, cur, color="tab:orange", lw=1.6, label="ACS712 Motor Current (A)")
    ax2.axhline(0.0, color="gray", ls="--", lw=0.8)
    ax2.set_ylabel("Current (A)")
    ax2.set_xlabel("Time (s)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper left", fontsize=8)

    fig.tight_layout()
    png_path = os.path.splitext(csv_path)[0] + "_plot.png"
    fig.savefig(png_path, dpi=150)
    plt.close(fig)
    print(f"[SAVED] Summary plot -> {png_path} (Tracking RMSE = {rmse:.2f} mm)")


def apply_cli_overrides(cfg: dict[str, dict[str, Any]], args: argparse.Namespace) -> None:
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
    if args.outdir is not None:
        cfg["logging"]["outdir"] = args.outdir
    if args.log:
        cfg["logging"]["enabled"] = True
    if args.no_log:
        cfg["logging"]["enabled"] = False


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Encoder-Only MediaPipe Whiffletree Teleoperation (no 7Semi, visual feedback only)"
    )
    parser.add_argument(
        "--config",
        default=DEFAULT_CONFIG_PATH,
        help=f"Path to YAML config file (default: {DEFAULT_CONFIG_PATH})",
    )
    parser.add_argument("--port", default=None, help="Override serial.port (e.g., COM3)")
    parser.add_argument("--baud", type=int, default=None, help="Override serial.baud")
    parser.add_argument("--cam", type=int, default=None, help="Override camera_mediapipe.cam_index")
    parser.add_argument("--deg-per-mm", type=float, default=None, help="Override kinematics.deg_per_mm")
    parser.add_argument("--max-mm", type=float, default=None, help="Override controller.max_stroke_mm")
    parser.add_argument("--max-vel", type=float, default=None, help="Override controller.max_vel_mm_s")
    parser.add_argument("--rate-hz", type=float, default=None, help="Override serial.rate_hz")
    parser.add_argument("--outdir", default=None, help="Override logging.outdir")
    parser.add_argument("--log", action="store_true", help="Enable CSV + PNG logging for this session")
    parser.add_argument("--no-log", action="store_true", help="Disable CSV logging for this session")
    args = parser.parse_args()

    cfg = load_yaml_config(args.config)
    apply_cli_overrides(cfg, args)

    try:
        import serial
    except ImportError:
        print("[ERROR] pyserial not installed. Run: pip install pyserial")
        sys.exit(1)

    ser_cfg = cfg["serial"]
    kin_cfg = cfg["kinematics"]
    cam_cfg = cfg["camera_mediapipe"]
    euro_cfg = cfg["one_euro_filter"]
    ctrl_cfg = cfg["controller"]
    log_cfg = cfg["logging"]

    port = ser_cfg["port"] or auto_detect_serial_port()
    if not port:
        print("[ERROR] Could not auto-detect ESP32 port. Set 'serial.port' in YAML or pass --port COMx.")
        sys.exit(1)

    baud = int(ser_cfg["baud"])
    ser = serial.Serial(port, baud, timeout=0.05)
    print(f"[CONNECTED] {port} @ {baud} baud")

    csv_file = None
    writer = None
    csv_path = None
    if bool(log_cfg["enabled"]):
        outdir = str(log_cfg["outdir"])
        os.makedirs(outdir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(outdir, f"mediapipe_teleop_encoder_{stamp}.csv")
        csv_file = open(csv_path, "w", newline="", encoding="utf-8")
        writer = csv.writer(csv_file)
        writer.writerow(CSV_COLUMNS)
        print(f"[LOGGING]   {csv_path}")

    store = EncoderTelemetryStore(
        initial_deg_per_mm=float(kin_cfg["deg_per_mm"]),
        auto_refine=bool(kin_cfg["auto_refine_deg_per_mm"]),
    )
    ctrl = EncoderTeleopController(
        max_stroke_mm=float(ctrl_cfg["max_stroke_mm"]),
        max_vel_mm_s=float(ctrl_cfg["max_vel_mm_s"]),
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

    print("[INIT] Waiting for ESP32 readiness...")
    time.sleep(float(ser_cfg["startup_wait_s"]))
    stream_ms = max(10, min(500, int(round(1000.0 / float(ser_cfg["rate_hz"])))))
    t0 = time.monotonic()
    serial_write(f"tel,{stream_ms}")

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

    flip_horizontal = bool(cam_cfg["flip_horizontal"])
    r_open = float(cam_cfg["r_open"])
    r_closed = float(cam_cfg["r_closed"])
    max_stroke_mm = float(ctrl_cfg["max_stroke_mm"])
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
    print("[READY] Encoder-Only Teleoperation starts PAUSED. Focus the webcam window:")
    print("  [Space] Arm/Pause | [O] Cal Open | [C] Cal Closed | [S] Save Cal to YAML")
    print("  [Z] Zero Encoder  | [H] Home 0°  | [X] E-Stop     | [Q/Esc] Quit")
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
            latest, deg_per_mm = store.get_latest_and_scale()

            x_cmd_mm = ctrl.x_cmd_mm
            cmd_deg = x_cmd_mm * deg_per_mm
            state_label = "PAUSED"

            if teleop_armed:
                x_cmd_mm, state_label = ctrl.step(x_des_mm, dt, hand_visible)
                cmd_deg = x_cmd_mm * deg_per_mm

                if (now - last_tx_t) >= tx_min_dt:
                    if last_sent_deg is None or abs(cmd_deg - last_sent_deg) >= tx_deadband_deg:
                        serial_write(f"a,{cmd_deg:.2f}")
                        last_sent_deg = cmd_deg
                        last_tx_t = now
            elif latest is not None:
                ctrl.reset(latest.encoder_mm)
                x_cmd_mm = latest.encoder_mm
                cmd_deg = latest.target_deg

            if latest is not None and writer is not None:
                tracking_err_mm = x_cmd_mm - latest.encoder_mm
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
                    latest.coast,
                    f"{last_raw_u:.4f}",
                    f"{last_filt_u:.4f}",
                    f"{x_des_mm:.3f}",
                    f"{x_cmd_mm:.3f}",
                    f"{cmd_deg:.2f}",
                    f"{tracking_err_mm:.3f}",
                    state_label,
                ])
                rows_written += 1
                if rows_written % 60 == 0 and csv_file is not None:
                    csv_file.flush()

            # --- Draw clean Encoder-Only HUD overlay on webcam frame ---
            color_map = {
                "PAUSED": (0, 165, 255),
                "TRACKING": (0, 220, 0),
                "HAND_LOST_HOLD": (0, 128, 255),
            }
            badge_col = color_map.get(state_label, (255, 255, 255))
            cv2.rectangle(frame, (8, 8), (500, 165), (20, 20, 20), -1)
            cv2.putText(
                frame,
                f"STATE: {state_label}  (ENCODER-ONLY)",
                (18, 34),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                badge_col,
                2,
            )
            cv2.putText(
                frame,
                f"MP Target: {x_des_mm:5.2f} mm (u={last_filt_u:.2f}) | Cmd: {x_cmd_mm:5.2f} mm",
                (18, 64),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.53,
                (230, 230, 230),
                1,
            )
            if latest is not None:
                err_mm = x_cmd_mm - latest.encoder_mm
                cv2.putText(
                    frame,
                    f"Encoder: {latest.encoder_mm:5.2f} mm ({latest.actual_deg:+6.1f} deg) | Err: {err_mm:+5.2f} mm",
                    (18, 92),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (100, 220, 255),
                    1,
                )
                cv2.putText(
                    frame,
                    f"Current: {latest.current_A:+5.3f} A | PWM: {latest.pwm:+4d} | Deg/mm: {deg_per_mm:+.2f}",
                    (18, 120),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (200, 255, 150),
                    1,
                )
            cv2.putText(
                frame,
                "[Space] Arm | [O/C] Cal | [S] Save YAML | [Z] Zero | [H] Home | [X] Stop | [Q] Quit",
                (18, 150),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.40,
                (180, 180, 180),
                1,
            )

            cv2.imshow("MediaPipe Encoder-Only Whiffletree Teleop", frame)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), ord("Q"), 27):
                break
            elif key == ord(" "):
                teleop_armed = not teleop_armed
                if teleop_armed:
                    ctrl.reset(latest.encoder_mm if latest is not None else 0.0)
                    last_sent_deg = None
                    print("[TELEOP] ARMED (encoder-only tracking)")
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
