#!/usr/bin/env python3
"""
Real-time keyboard teleoperation & sensor monitor for the motor + encoder + 7Semi MLX90393 + ACS712.

Talks to the ESP32 firmware (src/main.cpp) in TELEOP mode:
  - Hold 'W' -> move motor clockwise (CW) at constant angular speed
  - Hold 'S' -> move motor anticlockwise (ACW) at constant angular speed
  - Release  -> actively hold the current angular position via the 100 Hz on-board PID
  - Streams Encoder (deg, counts, mm), 7Semi (Bx, By, Bz, |B| in mT), and Current (A) at 50 Hz.

Controls (work whether the terminal OR the live plot window is focused):
  W (hold)      Move clockwise (CW) at constant speed
  S (hold)      Move anticlockwise (ACW) at constant speed
  Space         Stop motion immediately and hold current angle
  E / Up        Fine step nudge clockwise (-step_deg)
  D / Down      Fine step nudge anticlockwise (+step_deg)
  [ or -        Decrease angular speed
  ] or =        Increase angular speed
  Z             Zero encoder & target angle at current shaft position
  C             Toggle Motor Coast (free shaft) vs Active PID Hold
  0 or H        Move target angle back to 0.0 deg
  I             Invert CW / ACW key direction mapping
  X             Emergency stop (PWM = 0, motor idle)
  Q / Esc       Safe quit (stops motor, saves CSV + plot)

Usage:
  Live teleop with real-time plot + terminal HUD:
      python scripts/teleop_motor.py --port COM3

  Terminal-only real-time HUD (no matplotlib window):
      python scripts/teleop_motor.py --port COM3 --no-plot

  Replay/plot a previously recorded teleop CSV:
      python scripts/teleop_motor.py --replay calibration_data/teleop_20261204_123500.csv

Dependencies:
  pip install pyserial numpy matplotlib
"""

import argparse
import csv
import ctypes
import math
import os
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from typing import Optional

# Firmware TEL line fields after "TEL," prefix (from src/main.cpp)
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
    "travel_err_mm",
    "Bx_ema_mT",
    "By_ema_mT",
    "Bz_ema_mT",
    "Bmag_ema_mT",
]


@dataclass(frozen=True)
class HallCalibration:
    """
    7Semi MLX90393 By (mT) -> linear displacement (mm) calibration.
    Refitted to teleop_20261208_155648.csv (0..24 mm taut range, X axis = encoder_mm):

        By(x) = -A / [1 + ((x - x1) / w)^2] ^ m

    A, w and m describe the magnet/sensor geometry and are shared by both directions. x1 is a small
    direction-dependent shift (~0.59 mm between FWD and REV) caused by mechanical backlash / lag
    between the encoder (motor angle) and the carriage the magnet rides on.
    """
    A_mT: float = 9.500598
    w_mm: float = 12.844512
    m: float = 2.426287
    x1_fwd_mm: float = -1.203166     # branch followed while encoder_mm is increasing
    x1_rev_mm: float = -1.796461     # branch followed while encoder_mm is decreasing
    min_abs_by_mT: float = 0.05      # clamp: avoids blow-up as |By| -> 0 (far end of travel)
    max_travel_mm: float = 30.0      # clamp: safe upper bound
    jump_mm: float = 5.0             # encoder step larger than this is treated as a re-zero ('z' key)


HALL_CAL = HallCalibration()


class HallTravelModel:
    """
    Converts By (mT) to estimated displacement (mm) using the calibrated inverse model

        x = x1_eff + w * sqrt( (A / |By|)^(1/m) - 1 )

    x1_eff follows a backlash ("play") operator driven by the encoder: it slides toward x1_fwd while
    the encoder moves forward and toward x1_rev while it moves backward, and is clamped between the two.
    This reproduces the measured FWD/REV hysteresis loop, including the flat region right after a
    reversal where the field does not change until the backlash is taken up (~0.8 mm of travel).
    The encoder is used only to pick this branch; the displacement value itself comes from By.
    """

    def __init__(self, cal: HallCalibration = HALL_CAL):
        self.cal = cal
        self.x1_eff = 0.5 * (cal.x1_fwd_mm + cal.x1_rev_mm)  # unknown branch until the first motion
        self._last_enc_mm: Optional[float] = None

    def update_encoder(self, enc_mm: float) -> None:
        """Advance the backlash state with the latest encoder reading (call once per sample)."""
        if self._last_enc_mm is not None:
            delta = enc_mm - self._last_enc_mm
            if abs(delta) <= self.cal.jump_mm:  # ignore the jump caused by re-zeroing the encoder
                self.x1_eff = min(self.cal.x1_fwd_mm, max(self.cal.x1_rev_mm, self.x1_eff + delta))
        self._last_enc_mm = enc_mm

    def estimate(self, by_mT: float) -> float:
        """Estimated displacement (mm) for a By reading, using the current backlash state."""
        c = self.cal
        b = max(abs(by_mT), c.min_abs_by_mT)
        ratio = (c.A_mT / b) ** (1.0 / c.m) - 1.0
        x = self.x1_eff + c.w_mm * math.sqrt(max(ratio, 0.0))
        return min(x, c.max_travel_mm)


def estimate_travel_mm_legacy(by_mT: float) -> float:
    """Previous cubic polynomial (FWD only, By -> mm). Kept only for A/B comparison; no longer used."""
    b = by_mT
    return (
        (1.017857e-01 * b * b * b)
        + (1.425838e+00 * b * b)
        + (7.858871e+00 * b)
        + 2.316307e+01
    )

# Windows virtual-key codes for smooth zero-stutter hold/release tracking
VK_W = 0x57
VK_S = 0x53


def enable_windows_ansi() -> None:
    """Enable ANSI escape sequences (for clean single-line HUD refresh) in Windows consoles."""
    if os.name != "nt":
        return
    try:
        kernel32 = ctypes.windll.kernel32
        handle = kernel32.GetStdHandle(-11)  # STD_OUTPUT_HANDLE
        mode = ctypes.c_uint32()
        if kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
            kernel32.SetConsoleMode(handle, mode.value | 0x0004)  # ENABLE_VIRTUAL_TERMINAL_PROCESSING
    except Exception:
        pass


def is_vk_physically_down(vk_code: int) -> bool:
    """Check physical key-down state on Windows (prevents OS key-repeat delay stutter)."""
    if os.name != "nt":
        return False
    try:
        return (ctypes.windll.user32.GetAsyncKeyState(vk_code) & 0x8000) != 0
    except Exception:
        return False


def auto_detect_serial_port() -> Optional[str]:
    """Attempt to auto-detect a single connected ESP32 / USB-UART COM port."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return None

    ports = list(list_ports.comports())
    if not ports:
        return None

    usb_keywords = ("cp210", "ch340", "ch910", "ftdi", "usb", "uart", "silicon labs", "esp32")
    usb_ports = [
        p for p in ports
        if any(k in (p.description or "").lower() or k in (p.manufacturer or "").lower() for k in usb_keywords)
    ]
    if len(usb_ports) == 1:
        return usb_ports[0].device
    if len(ports) == 1:
        return ports[0].device
    return None


def list_available_ports() -> str:
    try:
        from serial.tools import list_ports
        ports = list(list_ports.comports())
        if not ports:
            return "  (no serial ports detected)"
        return "\n".join(f"  {p.device}: {p.description}" for p in ports)
    except ImportError:
        return "  (pyserial not installed)"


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
    bx_ema_mT: float
    by_ema_mT: float
    bz_ema_mT: float
    bmag_ema_mT: float
    hall_travel_mm: float
    hall_travel_ema_mm: float
    travel_err_mm: float


class TelemetryStore:
    """Thread-safe ring buffer + latest-sample store for real-time HUD and plotting."""

    def __init__(self, alpha: float = 0.2, max_points: int = 12000, alpha_max: float = 0.85, adapt_span_mT: float = 0.05):
        self.alpha = alpha
        self.alpha_max = max(alpha, alpha_max)
        self.adapt_span_mT = max(adapt_span_mT, 1e-4)
        self.lock = threading.Lock()
        self.samples: deque[TeleopSample] = deque(maxlen=max_points)
        self.latest: Optional[TeleopSample] = None
        self.total_count = 0
        self._ema = [None, None, None]
        self._ema_bmag: Optional[float] = None
        self.hall_model = HallTravelModel()

    def _adaptive_ema(self, prev: Optional[float], raw_val: float) -> float:
        """Velocity-adaptive EMA: smooth when stationary (alpha), fast on moves/reversals (alpha_max)."""
        if prev is None:
            return raw_val
        frac = min(abs(raw_val - prev) / self.adapt_span_mT, 1.0)
        a = self.alpha + (self.alpha_max - self.alpha) * frac
        return a * raw_val + (1.0 - a) * prev

    def add(self, t_host: float, row: dict) -> TeleopSample:
        bx = float(row["Bx_mT"])
        by = float(row["By_mT"])
        bz = float(row["Bz_mT"])
        bmag = float(row["Bmag_mT"])
        enc_mm = float(row["encoder_mm"])
        raw_b = (bx, by, bz)

        with self.lock:
            for i in range(3):
                self._ema[i] = self._adaptive_ema(self._ema[i], raw_b[i])
            self._ema_bmag = self._adaptive_ema(self._ema_bmag, bmag)

            self.hall_model.update_encoder(enc_mm)
            hall_mm = self.hall_model.estimate(by)
            hall_ema_mm = self.hall_model.estimate(float(self._ema[1]))
            err_mm = hall_mm - enc_mm

            sample = TeleopSample(
                host_time_s=t_host,
                esp_ms=int(float(row["esp_ms"])),
                counts=int(float(row["counts"])),
                target_deg=float(row["target_deg"]),
                actual_deg=float(row["actual_deg"]),
                encoder_mm=enc_mm,
                vel_deg_s=float(row["vel_deg_s"]),
                current_A=float(row["current_A"]),
                pwm=int(float(row["pwm"])),
                bx_mT=bx,
                by_mT=by,
                bz_mT=bz,
                bmag_mT=bmag,
                temp_C=float(row["temp_C"]),
                saturated=int(float(row["saturated"])),
                coast=int(float(row["coast"])),
                bx_ema_mT=float(self._ema[0]),
                by_ema_mT=float(self._ema[1]),
                bz_ema_mT=float(self._ema[2]),
                bmag_ema_mT=float(self._ema_bmag),
                hall_travel_mm=hall_mm,
                hall_travel_ema_mm=hall_ema_mm,
                travel_err_mm=err_mm,
            )
            self.samples.append(sample)
            self.latest = sample
            self.total_count += 1
            return sample

    def get_latest(self) -> Optional[TeleopSample]:
        with self.lock:
            return self.latest

    def snapshot_arrays(self, window_s: Optional[float] = None):
        import numpy as np

        with self.lock:
            if not self.samples:
                return None
            if window_s is not None and window_s > 0:
                t_cut = self.samples[-1].host_time_s - window_s
                items = [s for s in self.samples if s.host_time_s >= t_cut]
            else:
                items = list(self.samples)

        if not items:
            return None

        return {
            "t": np.array([s.host_time_s for s in items], dtype=float),
            "target_deg": np.array([s.target_deg for s in items], dtype=float),
            "actual_deg": np.array([s.actual_deg for s in items], dtype=float),
            "encoder_mm": np.array([s.encoder_mm for s in items], dtype=float),
            "hall_mm_raw": np.array([s.hall_travel_mm for s in items], dtype=float),
            "hall_mm_ema": np.array([s.hall_travel_ema_mm for s in items], dtype=float),
            "travel_err_mm": np.array([s.travel_err_mm for s in items], dtype=float),
            "current_A": np.array([s.current_A for s in items], dtype=float),
            "bx_raw": np.array([s.bx_mT for s in items], dtype=float),
            "by_raw": np.array([s.by_mT for s in items], dtype=float),
            "bz_raw": np.array([s.bz_mT for s in items], dtype=float),
            "bx_ema": np.array([s.bx_ema_mT for s in items], dtype=float),
            "by_ema": np.array([s.by_ema_mT for s in items], dtype=float),
            "bz_ema": np.array([s.bz_ema_mT for s in items], dtype=float),
            "bmag": np.array([s.bmag_mT for s in items], dtype=float),
        }


class KeyboardTeleopState:
    """
    Combines terminal keypresses (msvcrt + Windows GetAsyncKeyState) and optional
    Matplotlib window key_press / key_release events without stutter or focus leaks.
    """

    def __init__(self, speed_deg_s: float, step_deg: float, invert_dir: bool):
        self.lock = threading.Lock()
        self.speed_deg_s = max(1.0, min(720.0, speed_deg_s))
        self.step_deg = max(0.2, min(180.0, step_deg))
        # Default per include/config.h: ACW = +deg, so CW = -deg (cw_sign = -1.0)
        self.cw_sign = 1.0 if invert_dir else -1.0
        self.coast_enabled = False

        # Hold tracking from terminal vs GUI plot window
        self._term_w_latched = False
        self._term_s_latched = False
        self._term_w_min_until = 0.0
        self._term_s_min_until = 0.0
        self._gui_w_down = False
        self._gui_s_down = False
        self._posix_w_until = 0.0
        self._posix_s_until = 0.0

        self.pending_commands: deque[str] = deque()
        self.quit_requested = False

    def cw_velocity(self) -> float:
        return self.cw_sign * self.speed_deg_s

    def acw_velocity(self) -> float:
        return -self.cw_sign * self.speed_deg_s

    def handle_discrete_key(self, key: str, latest: Optional[TeleopSample]) -> Optional[str]:
        """Process one-shot action keys; returns an optional status note to print."""
        k = key.lower()
        with self.lock:
            if k in ("q", "escape", "\x1b", "\x03"):
                self.quit_requested = True
                return None

            if k == " ":
                self._clear_holds_locked()
                self.pending_commands.append("v,0")
                return "Hold current angle (velocity = 0)"

            if k == "x":
                self._clear_holds_locked()
                self.coast_enabled = False
                self.pending_commands.append("x")
                return "EMERGENCY STOP sent ('x' -> PWM = 0)"

            if k in ("[", "-", "_"):
                self.speed_deg_s = max(2.0, round(self.speed_deg_s - 5.0, 1))
                return f"Angular speed = {self.speed_deg_s:.1f} deg/s"

            if k in ("]", "=", "+"):
                self.speed_deg_s = min(720.0, round(self.speed_deg_s + 5.0, 1))
                return f"Angular speed = {self.speed_deg_s:.1f} deg/s"

            if k == "z":
                self._clear_holds_locked()
                self.pending_commands.append("zt")
                return "Zeroing encoder & target angle at current position ('zt')"

            if k == "c":
                self._clear_holds_locked()
                self.coast_enabled = not self.coast_enabled
                self.pending_commands.append(f"tc,{1 if self.coast_enabled else 0}")
                return "Motor COAST (free shaft)" if self.coast_enabled else "Active PID HOLD re-engaged"

            if k in ("0", "h"):
                self._clear_holds_locked()
                self.coast_enabled = False
                self.pending_commands.append("a,0.00")
                return "Target angle -> 0.00 deg"

            if k == "i":
                self.cw_sign = -self.cw_sign
                cw_str = "+deg" if self.cw_sign > 0 else "-deg"
                return f"Direction flipped: W (CW) now maps to {cw_str}/s"

            if k in ("e", "up"):
                self._clear_holds_locked()
                self.coast_enabled = False
                base = latest.target_deg if latest is not None else 0.0
                target = base + self.cw_sign * self.step_deg
                self.pending_commands.append(f"a,{target:.2f}")
                return f"Step CW -> target = {target:.2f} deg"

            if k in ("d", "down"):
                self._clear_holds_locked()
                self.coast_enabled = False
                base = latest.target_deg if latest is not None else 0.0
                target = base - self.cw_sign * self.step_deg
                self.pending_commands.append(f"a,{target:.2f}")
                return f"Step ACW -> target = {target:.2f} deg"

        return None

    def on_terminal_hold_key(self, key_char: str) -> None:
        now = time.monotonic()
        k = key_char.lower()
        with self.lock:
            if k == "w":
                self.coast_enabled = False
                self._term_s_latched = False
                if os.name == "nt":
                    self._term_w_latched = True
                    self._term_w_min_until = now + 0.06
                else:
                    self._posix_w_until = now + 0.45
                    self._posix_s_until = 0.0
            elif k == "s":
                self.coast_enabled = False
                self._term_w_latched = False
                if os.name == "nt":
                    self._term_s_latched = True
                    self._term_s_min_until = now + 0.06
                else:
                    self._posix_s_until = now + 0.45
                    self._posix_w_until = 0.0

    def on_gui_key_press(self, key: Optional[str], latest: Optional[TeleopSample]) -> Optional[str]:
        if not key:
            return None
        k = key.lower()
        if k == "w":
            with self.lock:
                self.coast_enabled = False
                self._gui_w_down = True
                self._gui_s_down = False
            return None
        if k == "s":
            with self.lock:
                self.coast_enabled = False
                self._gui_s_down = True
                self._gui_w_down = False
            return None
        return self.handle_discrete_key(k, latest)

    def on_gui_key_release(self, key: Optional[str]) -> None:
        if not key:
            return
        k = key.lower()
        with self.lock:
            if k == "w":
                self._gui_w_down = False
            elif k == "s":
                self._gui_s_down = False

    def clear_gui_holds(self) -> None:
        with self.lock:
            self._gui_w_down = False
            self._gui_s_down = False

    def _clear_holds_locked(self) -> None:
        self._term_w_latched = False
        self._term_s_latched = False
        self._term_w_min_until = 0.0
        self._term_s_min_until = 0.0
        self._gui_w_down = False
        self._gui_s_down = False
        self._posix_w_until = 0.0
        self._posix_s_until = 0.0

    def compute_desired_velocity(self) -> tuple[float, str]:
        """Returns (desired_vel_deg_s, mode_label)."""
        now = time.monotonic()
        with self.lock:
            if os.name == "nt":
                if self._term_w_latched and now >= self._term_w_min_until and not is_vk_physically_down(VK_W):
                    self._term_w_latched = False
                if self._term_s_latched and now >= self._term_s_min_until and not is_vk_physically_down(VK_S):
                    self._term_s_latched = False

            w_active = self._term_w_latched or self._gui_w_down or (now < self._posix_w_until)
            s_active = self._term_s_latched or self._gui_s_down or (now < self._posix_s_until)

            if w_active and not s_active:
                return self.cw_sign * self.speed_deg_s, "CW "
            if s_active and not w_active:
                return -self.cw_sign * self.speed_deg_s, "ACW"
            if self.coast_enabled:
                return 0.0, "COAST"
            return 0.0, "HOLD"

    def pop_pending_commands(self) -> list[str]:
        with self.lock:
            cmds = list(self.pending_commands)
            self.pending_commands.clear()
            return cmds


def parse_tel_line(line: str) -> Optional[dict]:
    parts = line.split(",")[1:]
    if len(parts) != len(TEL_FIELDS):
        return None
    return dict(zip(TEL_FIELDS, parts))


def poll_terminal_keys_windows(teleop: KeyboardTeleopState, store: TelemetryStore, log_fn) -> None:
    """Non-blocking console reader on Windows using msvcrt."""
    import msvcrt

    while msvcrt.kbhit():
        ch = msvcrt.getwch()
        # Extended key prefix (arrows, function keys)
        if ch in ("\x00", "\xe0"):
            if msvcrt.kbhit():
                ext = msvcrt.getwch()
                mapped = {"H": "up", "P": "down"}.get(ext)
                if mapped:
                    note = teleop.handle_discrete_key(mapped, store.get_latest())
                    if note:
                        log_fn(f"[KEY] {note}")
            continue

        if ch.lower() in ("w", "s"):
            teleop.on_terminal_hold_key(ch)
        else:
            note = teleop.handle_discrete_key(ch, store.get_latest())
            if note:
                log_fn(f"[KEY] {note}")


def create_live_figure(teleop: KeyboardTeleopState, store: TelemetryStore, alpha: float, port_label: str, log_fn):
    import matplotlib as mpl
    import matplotlib.pyplot as plt

    # Disable Matplotlib default keybindings that collide with 's', 'q', 'c', 'h', 'f', etc.
    for rc_key in (
        "keymap.save",
        "keymap.quit",
        "keymap.home",
        "keymap.back",
        "keymap.forward",
        "keymap.fullscreen",
        "keymap.grid",
        "keymap.grid_minor",
        "keymap.yscale",
        "keymap.xscale",
    ):
        if rc_key in mpl.rcParams:
            mpl.rcParams[rc_key] = []

    fig, (ax_mm, ax_ang, ax_mag, ax_cur) = plt.subplots(4, 1, sharex=True, figsize=(12.5, 9.5))
    try:
        fig.canvas.manager.set_window_title(f"Motor Angular Teleop & 7Semi Travel Comparison ({port_label})")
    except Exception:
        pass

    # Panel 1: Travel Comparison — Encoder (mm) vs calibrated By -> mm model (mm)
    line_enc_mm, = ax_mm.plot([], [], color="black", lw=2.0, label="Encoder Travel (mm)")
    line_hall_mm_raw, = ax_mm.plot([], [], color="tab:cyan", lw=0.8, alpha=0.35, label="7Semi By Est. raw (mm)")
    line_hall_mm_ema, = ax_mm.plot(
        [], [], color="tab:blue", lw=1.9, ls="--", label=f"7Semi By Est. EMA (mm, α={alpha:g})"
    )
    ax_mm.set_ylabel("Travel (mm)")
    ax_mm.grid(True, alpha=0.3)
    ax_mm.legend(loc="upper left", ncol=3, fontsize=8)

    # Panel 2: Encoder Actual vs Target Angle
    line_target_deg, = ax_ang.plot([], [], "k--", lw=1.2, alpha=0.75, label="Target Angle (deg)")
    line_actual_deg, = ax_ang.plot([], [], color="tab:purple", lw=1.9, label="Encoder Angle (deg)")
    ax_ang.set_ylabel("Angle (deg)")
    ax_ang.grid(True, alpha=0.3)
    ax_ang.legend(loc="upper left", ncol=2, fontsize=8)

    # Panel 3: 7Semi MLX90393 Bx, By, Bz, |B|
    line_bx_raw, = ax_mag.plot([], [], color="tab:red", lw=0.6, alpha=0.25)
    line_by_raw, = ax_mag.plot([], [], color="tab:green", lw=0.6, alpha=0.25)
    line_bz_raw, = ax_mag.plot([], [], color="tab:blue", lw=0.6, alpha=0.25)
    line_bx, = ax_mag.plot([], [], color="tab:red", lw=1.6, label=f"Bx EMA (α={alpha:g})")
    line_by, = ax_mag.plot([], [], color="tab:green", lw=1.6, label=f"By EMA (α={alpha:g})")
    line_bz, = ax_mag.plot([], [], color="tab:blue", lw=1.6, label=f"Bz EMA (α={alpha:g})")
    line_bmag, = ax_mag.plot([], [], color="black", lw=1.3, ls=":", label="|B| (mT)")
    ax_mag.set_ylabel("7Semi Field (mT)")
    ax_mag.grid(True, alpha=0.3)
    ax_mag.legend(loc="upper left", ncol=4, fontsize=8)

    # Panel 4: ACS712 Current Sensor
    line_cur, = ax_cur.plot([], [], color="tab:orange", lw=1.8, label="Motor Current (A)")
    ax_cur.axhline(0.0, color="gray", lw=0.8, ls="--", alpha=0.6)
    ax_cur.set_ylabel("Current (A)")
    ax_cur.set_xlabel("Time (s)")
    ax_cur.grid(True, alpha=0.3)
    ax_cur.legend(loc="upper left", fontsize=8)

    title_text = fig.suptitle(
        "Hold [W] = CW | Hold [S] = ACW | [Space] = Hold | [ [ / ] ] = Speed | [Z] = Zero | [C] = Coast | [X] = E-Stop | [Q] = Quit",
        fontsize=10,
        fontweight="bold",
    )
    fig.tight_layout(rect=[0, 0, 1, 0.95])

    def _on_press(event):
        note = teleop.on_gui_key_press(event.key, store.get_latest())
        if note:
            log_fn(f"[KEY] {note}")

    def _on_release(event):
        teleop.on_gui_key_release(event.key)

    def _on_leave(_event):
        teleop.clear_gui_holds()

    def _on_close(_event):
        teleop.quit_requested = True

    fig.canvas.mpl_connect("key_press_event", _on_press)
    fig.canvas.mpl_connect("key_release_event", _on_release)
    fig.canvas.mpl_connect("figure_leave_event", _on_leave)
    fig.canvas.mpl_connect("close_event", _on_close)

    artists = {
        "axes": (ax_mm, ax_ang, ax_mag, ax_cur),
        "title": title_text,
        "enc_mm": line_enc_mm,
        "hall_mm_raw": line_hall_mm_raw,
        "hall_mm_ema": line_hall_mm_ema,
        "target_deg": line_target_deg,
        "actual_deg": line_actual_deg,
        "bx_raw": line_bx_raw,
        "by_raw": line_by_raw,
        "bz_raw": line_bz_raw,
        "bx": line_bx,
        "by": line_by,
        "bz": line_bz,
        "bmag": line_bmag,
        "cur": line_cur,
    }
    return fig, artists


def update_live_figure(artists: dict, snap: Optional[dict], latest: Optional[TeleopSample], mode_str: str, speed_deg_s: float) -> None:
    import numpy as np

    if snap is None or snap["t"].size == 0:
        return

    t = snap["t"]
    ax_mm, ax_ang, ax_mag, ax_cur = artists["axes"]

    artists["enc_mm"].set_data(t, snap["encoder_mm"])
    artists["hall_mm_raw"].set_data(t, snap["hall_mm_raw"])
    artists["hall_mm_ema"].set_data(t, snap["hall_mm_ema"])

    artists["target_deg"].set_data(t, snap["target_deg"])
    artists["actual_deg"].set_data(t, snap["actual_deg"])

    artists["bx_raw"].set_data(t, snap["bx_raw"])
    artists["by_raw"].set_data(t, snap["by_raw"])
    artists["bz_raw"].set_data(t, snap["bz_raw"])
    artists["bx"].set_data(t, snap["bx_ema"])
    artists["by"].set_data(t, snap["by_ema"])
    artists["bz"].set_data(t, snap["bz_ema"])
    artists["bmag"].set_data(t, snap["bmag"])

    artists["cur"].set_data(t, snap["current_A"])

    t_min = float(t[0])
    t_max = max(float(t[-1]), t_min + 1.0)
    ax_mm.set_xlim(t_min, t_max)

    def _autoscale_y(ax, arrays, min_span: float):
        vals = np.concatenate(arrays)
        vals = vals[np.isfinite(vals)]
        if vals.size == 0:
            return
        lo, hi = float(vals.min()), float(vals.max())
        span = max(hi - lo, min_span)
        pad = span * 0.12
        mid = 0.5 * (lo + hi)
        if (hi - lo) < min_span:
            ax.set_ylim(mid - 0.5 * min_span - pad, mid + 0.5 * min_span + pad)
        else:
            ax.set_ylim(lo - pad, hi + pad)

    _autoscale_y(ax_mm, [snap["encoder_mm"], snap["hall_mm_raw"], snap["hall_mm_ema"]], min_span=2.0)
    _autoscale_y(ax_ang, [snap["target_deg"], snap["actual_deg"]], min_span=10.0)
    _autoscale_y(ax_mag, [snap["bx_raw"], snap["by_raw"], snap["bz_raw"], snap["bmag"]], min_span=0.5)
    _autoscale_y(ax_cur, [snap["current_A"]], min_span=0.3)

    if latest is not None:
        sat_tag = " [SAT!]" if latest.saturated else ""
        win_rmse = float(np.sqrt(np.mean(snap["travel_err_mm"] ** 2)))
        artists["title"].set_text(
            f"[{mode_str} | ±{speed_deg_s:.0f}°/s]  "
            f"Enc: {latest.encoder_mm:+6.2f} mm  vs  7Semi: {latest.hall_travel_mm:+6.2f} mm "
            f"(Err: {latest.travel_err_mm:+5.2f} mm, RMSE: {win_rmse:.2f} mm)  |  "
            f"Ang: {latest.actual_deg:+7.2f}°  |  I: {latest.current_A:+6.3f} A  |  "
            f"By: {latest.by_mT:+6.3f} mT  (|B|: {latest.bmag_mT:6.3f} mT){sat_tag}"
        )


def format_hud_line(latest: TeleopSample, mode_str: str, speed_deg_s: float) -> str:
    sat = " SAT!" if latest.saturated else ""
    return (
        f"[{mode_str:<5} {speed_deg_s:4.0f}deg/s] "
        f"Ang:{latest.actual_deg:+7.2f}deg | "
        f"Enc:{latest.encoder_mm:+6.2f}mm  7Semi:{latest.hall_travel_mm:+6.2f}mm (Err:{latest.travel_err_mm:+5.2f}mm) | "
        f"I:{latest.current_A:+6.3f}A | "
        f"|B|:{latest.bmag_mT:6.3f}mT (Bx:{latest.bx_mT:+6.2f} By:{latest.by_mT:+6.2f} Bz:{latest.bz_mT:+6.2f}){sat}"
    )


def print_travel_comparison_summary(store: TelemetryStore) -> None:
    import numpy as np

    snap = store.snapshot_arrays(window_s=None)
    if snap is None or snap["t"].size == 0:
        return

    enc = snap["encoder_mm"]
    hall_raw = snap["hall_mm_raw"]
    hall_ema = snap["hall_mm_ema"]
    err_raw = hall_raw - enc
    err_ema = hall_ema - enc

    print("\n" + "=" * 78)
    print("TRAVEL ESTIMATE COMPARISON SUMMARY (7Semi By -> mm calibrated model vs Encoder)")
    print("=" * 78)
    print(f"Samples Recorded       : {enc.size}")
    print(f"Encoder Travel Span    : {enc.min():+7.3f} mm  to  {enc.max():+7.3f} mm")
    print(f"7Semi Est. Travel Span : {hall_raw.min():+7.3f} mm  to  {hall_raw.max():+7.3f} mm")
    print("-" * 78)
    print(
        f"Raw 7Semi - Encoder    : Bias={err_raw.mean():+6.3f} mm | "
        f"MAE={np.mean(np.abs(err_raw)):6.3f} mm | "
        f"RMSE={np.sqrt(np.mean(err_raw ** 2)):6.3f} mm | "
        f"Max|Err|={np.max(np.abs(err_raw)):6.3f} mm"
    )
    print(
        f"EMA 7Semi - Encoder    : Bias={err_ema.mean():+6.3f} mm | "
        f"MAE={np.mean(np.abs(err_ema)):6.3f} mm | "
        f"RMSE={np.sqrt(np.mean(err_ema ** 2)):6.3f} mm | "
        f"Max|Err|={np.max(np.abs(err_ema)):6.3f} mm"
    )
    print("=" * 78)


def run_live(args) -> None:
    try:
        import serial
    except ImportError:
        print("[ERROR] pyserial not installed. Run: pip install pyserial")
        sys.exit(1)

    enable_windows_ansi()

    port = args.port or auto_detect_serial_port()
    if not port:
        print("[ERROR] Please specify --port COMx. Detected serial ports:")
        print(list_available_ports())
        sys.exit(1)

    use_plot = not args.no_plot
    if use_plot:
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print("[WARN] matplotlib/numpy not installed; falling back to --no-plot terminal mode.")
            use_plot = False

    csv_file = None
    writer = None
    csv_path = None
    if not args.no_log:
        os.makedirs(args.outdir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(args.outdir, f"teleop_{stamp}.csv")
        csv_file = open(csv_path, "w", newline="", encoding="utf-8")
        writer = csv.writer(csv_file)
        writer.writerow(CSV_COLUMNS)

    try:
        ser = serial.Serial(port, args.baud, timeout=0.05)
    except Exception as exc:
        if csv_file:
            csv_file.close()
        print(f"[ERROR] Could not open {port} @ {args.baud}: {exc}")
        print("Available serial ports:")
        print(list_available_ports())
        sys.exit(1)

    print("=" * 94)
    print(f"[CONNECTED] {port} @ {args.baud} baud")
    if csv_path:
        print(f"[LOGGING]   {csv_path}")
    print("[CONTROLS]  Hold W = Clockwise (CW)   | Hold S = Anticlockwise (ACW) | Release = PID Hold")
    print("            E / Up = Step CW          | D / Down = Step ACW          | [ / ]   = -/+ Speed")
    print("            Space  = Stop & Hold      | C = Coast/Hold Toggle        | Z       = Zero Angle")
    print("            0 / H  = Return to 0 deg  | I = Flip CW/ACW              | X       = Emergency Stop")
    print("            Q / Esc = Safe Quit")
    print("=" * 94)

    store = TelemetryStore(alpha=args.alpha)
    teleop = KeyboardTeleopState(speed_deg_s=args.speed, step_deg=args.step_deg, invert_dir=args.invert_dir)
    stop_event = threading.Event()
    console_lock = threading.Lock()
    boot_ready_event = threading.Event()
    saw_boot_banner = threading.Event()
    unknown_tel_warned = False
    t0 = time.monotonic()

    def safe_print(msg: str) -> None:
        with console_lock:
            # Clear current in-place HUD line before printing an event message
            sys.stdout.write(f"\r\033[K{msg}\n")
            sys.stdout.flush()

    def serial_write(cmd: str) -> None:
        try:
            ser.write((cmd + "\n").encode("utf-8"))
        except Exception as exc:
            if not stop_event.is_set():
                safe_print(f"[SERIAL WARN] Write failed: {exc}")

    def reader_loop() -> None:
        nonlocal unknown_tel_warned
        rows_written = 0
        while not stop_event.is_set():
            try:
                raw = ser.readline()
            except Exception as exc:
                if not stop_event.is_set():
                    safe_print(f"[SERIAL WARN] Read failed: {exc}")
                break

            if not raw:
                continue

            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            if "Booting 7Semi" in line or "Calibrating ACS712" in line:
                saw_boot_banner.set()
            if "Emergency stop" in line and "=====" in line:
                boot_ready_event.set()

            if line.startswith("TEL_HEADER,") or line.startswith("HEADER,"):
                continue

            if line.startswith("TEL,"):
                boot_ready_event.set()
                parsed = parse_tel_line(line)
                if parsed is None:
                    continue
                try:
                    t_now = time.monotonic() - t0
                    sample = store.add(t_now, parsed)
                except ValueError:
                    continue

                if writer is not None:
                    writer.writerow([
                        f"{sample.host_time_s:.4f}",
                        sample.esp_ms,
                        sample.counts,
                        f"{sample.target_deg:.2f}",
                        f"{sample.actual_deg:.2f}",
                        f"{sample.encoder_mm:.3f}",
                        f"{sample.vel_deg_s:.2f}",
                        f"{sample.current_A:.3f}",
                        sample.pwm,
                        f"{sample.bx_mT:.4f}",
                        f"{sample.by_mT:.4f}",
                        f"{sample.bz_mT:.4f}",
                        f"{sample.bmag_mT:.4f}",
                        f"{sample.temp_C:.2f}",
                        sample.saturated,
                        sample.coast,
                        f"{sample.hall_travel_mm:.4f}",
                        f"{sample.hall_travel_ema_mm:.4f}",
                        f"{sample.travel_err_mm:.4f}",
                        f"{sample.bx_ema_mT:.5f}",
                        f"{sample.by_ema_mT:.5f}",
                        f"{sample.bz_ema_mT:.5f}",
                        f"{sample.bmag_ema_mT:.5f}",
                    ])
                    rows_written += 1
                    if rows_written % 100 == 0 and csv_file is not None:
                        csv_file.flush()
                continue

            if "Unknown command" in line and not unknown_tel_warned:
                unknown_tel_warned = True
                safe_print(
                    "[FIRMWARE NOTICE] ESP32 did not recognize 'tel'. "
                    "Please upload the updated src/main.cpp firmware once ('pio run -t upload')!"
                )
            safe_print(line)

    rx_thread = threading.Thread(target=reader_loop, daemon=True)
    rx_thread.start()

    # Wait gracefully if opening the serial port triggered an ESP32 reset + ACS712 zero calibration
    safe_print("[INIT] Waiting for ESP32 readiness (keep motor unloaded if calibrating ACS712)...")
    time.sleep(1.15)
    if saw_boot_banner.is_set():
        boot_ready_event.wait(timeout=3.5)

    stream_ms = max(10, min(500, int(round(1000.0 / args.rate_hz))))
    t0 = time.monotonic()
    serial_write(f"tel,{stream_ms}")

    # Optional POSIX non-blocking stdin setup for Linux/macOS
    posix_old_attrs = None
    if os.name != "nt" and sys.stdin.isatty():
        try:
            import termios
            import tty
            posix_old_attrs = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
        except Exception:
            posix_old_attrs = None

    fig = None
    artists = None
    if use_plot:
        import matplotlib.pyplot as plt
        plt.ion()
        fig, artists = create_live_figure(teleop, store, args.alpha, port, safe_print)
        plt.show(block=False)

    last_sent_vel: Optional[float] = None
    last_vel_send_t = 0.0
    last_hud_t = 0.0
    last_plot_t = 0.0

    try:
        while not stop_event.is_set() and not teleop.quit_requested:
            now = time.monotonic()

            # 1. Poll terminal keyboard input
            if os.name == "nt":
                poll_terminal_keys_windows(teleop, store, safe_print)
            elif posix_old_attrs is not None:
                import select
                while select.select([sys.stdin], [], [], 0.0)[0]:
                    ch = sys.stdin.read(1)
                    if ch.lower() in ("w", "s"):
                        teleop.on_terminal_hold_key(ch)
                    else:
                        note = teleop.handle_discrete_key(ch, store.get_latest())
                        if note:
                            safe_print(f"[KEY] {note}")

            # 2. Send queued discrete commands (zt, tc, a, x, etc.)
            for cmd in teleop.pop_pending_commands():
                serial_write(cmd)
                if cmd == "v,0" or cmd == "x" or cmd.startswith("a,") or cmd.startswith("tc,"):
                    last_sent_vel = 0.0
                    last_vel_send_t = now

            # 3. Compute & stream angular velocity command + watchdog heartbeat (every 100 ms while moving)
            desired_vel, mode_str = teleop.compute_desired_velocity()
            vel_changed = (last_sent_vel is None) or (abs(desired_vel - last_sent_vel) > 1e-3)
            need_heartbeat = (abs(desired_vel) > 1e-3) and ((now - last_vel_send_t) >= 0.10)

            if vel_changed or need_heartbeat:
                serial_write(f"v,{desired_vel:.2f}")
                last_sent_vel = desired_vel
                last_vel_send_t = now

            # 4. Refresh single-line terminal HUD (~15 Hz)
            latest = store.get_latest()
            if latest is not None and (now - last_hud_t) >= 0.065:
                last_hud_t = now
                hud = format_hud_line(latest, mode_str, teleop.speed_deg_s)
                with console_lock:
                    sys.stdout.write(f"\r\033[K{hud}")
                    sys.stdout.flush()

            # 5. Refresh live Matplotlib dashboard (~15 Hz) or sleep briefly
            if use_plot and fig is not None and artists is not None:
                import matplotlib.pyplot as plt
                if not plt.fignum_exists(fig.number):
                    break
                if (now - last_plot_t) >= 0.065:
                    last_plot_t = now
                    snap = store.snapshot_arrays(window_s=args.window)
                    update_live_figure(artists, snap, latest, mode_str, teleop.speed_deg_s)
                    fig.canvas.draw_idle()
                fig.canvas.flush_events()
                time.sleep(0.015)
            else:
                time.sleep(0.015)

    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        if posix_old_attrs is not None:
            try:
                import termios
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, posix_old_attrs)
            except Exception:
                pass

        safe_print("[CLOSING] Stopping motor ('v,0' + 'x') and closing serial port...")
        try:
            ser.write(b"v,0\nx\n")
            ser.flush()
            time.sleep(0.15)
        except Exception:
            pass
        rx_thread.join(timeout=1.0)
        ser.close()
        if csv_file is not None:
            csv_file.flush()
            csv_file.close()

    total = store.total_count
    if csv_path:
        if total == 0:
            try:
                os.remove(csv_path)
            except OSError:
                pass
            print("[DONE] No telemetry samples received; empty CSV removed.")
            return
        print(f"[SAVED] CSV ({total} samples) -> {csv_path}")

    if total > 0:
        try:
            print_travel_comparison_summary(store)
        except ImportError:
            pass

    if use_plot and fig is not None and artists is not None and total > 0:
        import matplotlib.pyplot as plt
        full_snap = store.snapshot_arrays(window_s=None)
        update_live_figure(artists, full_snap, store.get_latest(), "DONE", teleop.speed_deg_s)
        if csv_path:
            png_path = os.path.splitext(csv_path)[0] + "_plot.png"
            fig.savefig(png_path, dpi=150)
            print(f"[SAVED] Plot -> {png_path}")
        plt.close(fig)


def run_replay(csv_path: str, alpha: float) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("[ERROR] Install numpy and matplotlib: pip install numpy matplotlib")
        sys.exit(1)

    store = TelemetryStore(alpha=alpha, max_points=500000)
    with open(csv_path, "r", newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                t = float(row["host_time_s"])
                store.add(t, row)
            except (KeyError, ValueError):
                continue

    if store.total_count == 0:
        print(f"[INFO] No valid teleop samples found in {csv_path}")
        return

    teleop_dummy = KeyboardTeleopState(speed_deg_s=0.0, step_deg=5.0, invert_dir=False)
    fig, artists = create_live_figure(teleop_dummy, store, alpha, os.path.basename(csv_path), print)
    snap = store.snapshot_arrays(window_s=None)
    update_live_figure(artists, snap, store.get_latest(), "REPLAY", 0.0)
    artists["title"].set_text(f"Teleop Session Replay: {os.path.basename(csv_path)} ({store.total_count} samples)")

    png_path = os.path.splitext(csv_path)[0] + "_plot.png"
    fig.savefig(png_path, dpi=150)
    print(f"[SAVED] Plot -> {png_path}")
    print_travel_comparison_summary(store)
    plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Real-time motor angular position teleoperation (W/S) + Encoder, 7Semi & Current readout"
    )
    parser.add_argument("--port", help="Serial COM port (e.g., COM3). Auto-detects if omitted.")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument(
        "--speed",
        type=float,
        default=30.0,
        help="Initial constant angular speed for W/S in deg/s (default: 30.0 deg/s)",
    )
    parser.add_argument(
        "--step-deg",
        type=float,
        default=5.0,
        help="Single-step nudge angle for E/D or Up/Down keys in deg (default: 5.0 deg)",
    )
    parser.add_argument(
        "--rate-hz",
        type=float,
        default=50.0,
        help="Real-time sensor telemetry stream rate from ESP32 in Hz (default: 50 Hz)",
    )
    parser.add_argument("--alpha", type=float, default=0.2, help="EMA filter alpha for Bx/By/Bz plot (default: 0.2)")
    parser.add_argument(
        "--window",
        type=float,
        default=20.0,
        help="Rolling time window in seconds for live plot (default: 20 s; 0 = full session)",
    )
    parser.add_argument(
        "--invert-dir",
        action="store_true",
        help="Swap W/S clockwise/anticlockwise sign (default: CW = -deg, ACW = +deg per config.h)",
    )
    parser.add_argument("--no-plot", action="store_true", help="Run with terminal HUD only (no Matplotlib window)")
    parser.add_argument("--no-log", action="store_true", help="Disable automatic CSV logging")
    parser.add_argument("--outdir", default="calibration_data", help="Folder for saved CSV & PNG logs")
    parser.add_argument("--replay", help="Replay and plot an existing teleop CSV file offline")
    args = parser.parse_args()

    if args.replay:
        run_replay(args.replay, args.alpha)
    else:
        run_live(args)


if __name__ == "__main__":
    main()