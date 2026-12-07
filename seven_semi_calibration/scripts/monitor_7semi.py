#!/usr/bin/env python3
"""
Live time-series monitor for the 7Semi MLX90393 (Bx, By, Bz) with an EMA filter.

Talks to the existing calibration firmware (src/main.cpp) over Serial, so the 'm'
command moves the mechanism with the PID and records raw MLX90393 samples at 100 Hz.

Usage:
  Live session (plots update while you type commands in this terminal):
      python scripts/monitor_7semi.py --port COM3
      python scripts/monitor_7semi.py --port COM3 --duration 30 --window 60

  Re-plot a CSV saved by this script (EMA is recomputed, so --alpha can be changed):
      python scripts/monitor_7semi.py --plot calibration_data/monitor_20261203_120000.csv

Commands (typed in the terminal and sent to the ESP32):
  m,<mm>          Move to <mm> and record for --duration seconds (or sample every --move-dt s if --sample-while-moving)
  m,<mm>,<sec>    Move to <mm> and record for <sec> s (or sample every <sec> s while moving if <sec> < 0.1 or --sample-while-moving)
  mv,<mm>[,dt]    Explicitly sample every [dt] s (default 0.01 s) while moving to <mm>, then hold
  rec,<sec>       Record <sec> seconds at the current position (no movement)
  t / z / zh / h  Taut-finder, zero, zero+hold, return home (same as the firmware)
  x               Emergency stop
  q               Quit (sends 'x', saves CSV + PNG, prints per-position statistics)

Dependencies:
  pip install pyserial numpy matplotlib
"""

import argparse
import csv
import math
import os
import threading
import time
from datetime import datetime

# Fields after the "DATA," prefix, as printed by emitRawSampleCsv() in src/main.cpp
DATA_FIELDS = [
    "cycle", "step_idx", "dir", "target_mm", "encoder_mm", "caliper_mm",
    "target_deg", "actual_deg", "current_A", "Bx_mT", "By_mT", "Bz_mT",
    "Bmag_mT", "sample_idx", "temp_C", "settled", "saturated",
]
OUT_COLUMNS = ["host_time_s"] + DATA_FIELDS + ["Bx_ema_mT", "By_ema_mT", "Bz_ema_mT"]
AXES = [("Bx", "tab:red"), ("By", "tab:green"), ("Bz", "tab:blue")]
GAP_S = 0.5  # A gap longer than this between samples starts a new recording segment


class SeriesBuffer:
    """Thread-safe store of raw + EMA samples, split into segments (one per recording/position)."""

    def __init__(self, alpha: float, gap_s: float = GAP_S):
        self.alpha = alpha
        self.gap_s = gap_s
        self.lock = threading.Lock()
        self.pt = []                      # plot time axis (NaN rows break lines between segments)
        self.raw = [[], [], []]
        self.ema = [[], [], []]
        self.markers = []                 # (segment start time, target_mm)
        self.records = []                 # (seg, t, target, bx, by, bz, ex, ey, ez) without NaN rows
        self._ema_state = [None, None, None]
        self._last_t = None
        self._last_target = None
        self.seg = 0

    def add(self, t: float, target_mm: float, b):
        with self.lock:
            new_seg = (
                self._last_t is None
                or (t - self._last_t) > self.gap_s
                or round(target_mm, 3) != round(self._last_target, 3)
            )
            if new_seg:
                if self._last_t is not None:
                    self.pt.append(math.nan)
                    for i in range(3):
                        self.raw[i].append(math.nan)
                        self.ema[i].append(math.nan)
                self.seg += 1
                self._ema_state = [None, None, None]  # restart EMA for each new recording
                self.markers.append((t, target_mm))

            e = []
            for i in range(3):
                prev = self._ema_state[i]
                val = b[i] if prev is None else self.alpha * b[i] + (1.0 - self.alpha) * prev
                self._ema_state[i] = val
                e.append(val)

            self.pt.append(t)
            for i in range(3):
                self.raw[i].append(b[i])
                self.ema[i].append(e[i])
            self.records.append((self.seg, t, target_mm, b[0], b[1], b[2], e[0], e[1], e[2]))
            self._last_t = t
            self._last_target = target_mm
            return e

    def snapshot(self):
        import numpy as np
        with self.lock:
            return (
                np.array(self.pt, dtype=float),
                [np.array(r, dtype=float) for r in self.raw],
                [np.array(r, dtype=float) for r in self.ema],
                list(self.markers),
            )


def parse_data_line(line: str):
    parts = line.split(",")[1:]
    if len(parts) != len(DATA_FIELDS):
        return None
    return dict(zip(DATA_FIELDS, parts))


def make_figure(alpha: float, title: str):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(12, 8))
    raw_lines, ema_lines = [], []
    for ax, (name, color) in zip(axes, AXES):
        r, = ax.plot([], [], color=color, lw=0.7, alpha=0.35, label=f"{name} raw")
        e, = ax.plot([], [], color=color, lw=1.8, label=f"{name} EMA (alpha={alpha:g})")
        raw_lines.append(r)
        ema_lines.append(e)
        ax.set_ylabel(f"{name} (mT)")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle(title)
    fig.tight_layout()
    return fig, axes, raw_lines, ema_lines


def update_figure(axes, raw_lines, ema_lines, snap, window_s, drawn_markers):
    import numpy as np
    pt, raw, ema, markers = snap
    finite = pt[np.isfinite(pt)]
    if finite.size == 0:
        return

    for i in range(3):
        raw_lines[i].set_data(pt, raw[i])
        ema_lines[i].set_data(pt, ema[i])

    t_last = float(finite.max())
    t_min = float(finite.min()) if not window_s else max(float(finite.min()), t_last - window_s)
    axes[0].set_xlim(t_min, max(t_last, t_min + 1.0))

    visible = np.isfinite(pt) & (pt >= t_min)
    for i, ax in enumerate(axes):
        vals = np.concatenate([raw[i][visible], ema[i][visible]])
        vals = vals[np.isfinite(vals)]
        if vals.size:
            lo, hi = float(vals.min()), float(vals.max())
            pad = max((hi - lo) * 0.1, 0.005)
            ax.set_ylim(lo - pad, hi + pad)

    # drawn_markers = [count_drawn, [(t, text_artist), ...]]
    for t, target in markers[drawn_markers[0]:]:
        for ax in axes:
            ax.axvline(t, color="gray", ls="--", lw=0.8, alpha=0.7)
        txt = axes[0].text(t, 1.02, f"{target:g} mm", transform=axes[0].get_xaxis_transform(),
                           fontsize=8, ha="left", va="bottom", color="dimgray")
        drawn_markers[1].append((t, txt))
    drawn_markers[0] = len(markers)

    x_lo, x_hi = axes[0].get_xlim()
    for t, txt in drawn_markers[1]:
        txt.set_visible(x_lo <= t <= x_hi)


def print_segment_stats(records):
    import numpy as np
    if not records:
        return
    arr = np.array(records, dtype=float)  # seg, t, target, bx, by, bz, ex, ey, ez
    print("\n" + "=" * 86)
    print("OUTPUT VARIATION PER RECORDING (raw vs. EMA)")
    print("=" * 86)
    print(f"{'seg':>3} {'target_mm':>9} {'N':>6} {'dur_s':>6} {'axis':>4} "
          f"{'mean_mT':>10} {'raw_std':>9} {'raw_p2p':>9} {'ema_std':>9} {'ema_p2p':>9}")
    for seg in np.unique(arr[:, 0]):
        s = arr[arr[:, 0] == seg]
        dur = s[-1, 1] - s[0, 1]
        for i, (name, _) in enumerate(AXES):
            raw = s[:, 3 + i]
            ema = s[:, 6 + i]
            print(f"{int(seg):>3} {s[0, 2]:>9.2f} {len(s):>6} {dur:>6.1f} {name:>4} "
                  f"{raw.mean():>10.4f} {raw.std():>9.4f} {np.ptp(raw):>9.4f} "
                  f"{ema.std():>9.4f} {np.ptp(ema):>9.4f}")
    print("=" * 86 + "\n")


def run_live(args):
    try:
        import serial
        import matplotlib.pyplot as plt
    except ImportError:
        print("[ERROR] Missing packages. Run: pip install pyserial numpy matplotlib")
        return

    os.makedirs(args.outdir, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(args.outdir, f"monitor_{stamp}.csv")
    png_path = os.path.splitext(csv_path)[0] + "_plot.png"

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    print(f"[CONNECTED] {args.port} @ {args.baud} baud")
    print(f"[LOGGING]   Raw + EMA samples -> {csv_path}")
    print(f"[TIP]       'm,<mm>' records {args.duration:g} s (or 'm,<mm>,<sec>'), 'mv,<mm>,<dt>' samples while moving,")
    print("            'rec,<sec>' records in place, 'x' stops motor, 'q' ends the session.")
    if args.sample_while_moving:
        print(f"[MODE]      --sample-while-moving active: 'm,<mm>[,dt]' samples during motion (default dt={args.move_dt:g} s).")
    print()

    buf = SeriesBuffer(args.alpha)
    stop = threading.Event()
    t0 = time.monotonic()

    csv_file = open(csv_path, "w", newline="", encoding="utf-8")
    writer = csv.writer(csv_file)
    writer.writerow(OUT_COLUMNS)

    def reader_loop():
        n = 0
        while not stop.is_set():
            try:
                raw_line = ser.readline()
            except Exception as exc:
                if not stop.is_set():
                    print(f"[SERIAL WARN] {exc}")
                break
            if not raw_line:
                continue
            line = raw_line.decode("utf-8", errors="replace").strip()
            if not line or line.startswith("HEADER,"):
                continue
            if not line.startswith("DATA,"):
                print(line)
                continue

            row = parse_data_line(line)
            if row is None:
                continue
            try:
                target = float(row["target_mm"])
                b = [float(row["Bx_mT"]), float(row["By_mT"]), float(row["Bz_mT"])]
            except ValueError:
                continue

            t = time.monotonic() - t0
            e = buf.add(t, target, b)
            writer.writerow([f"{t:.4f}"] + [row[k] for k in DATA_FIELDS] + [f"{v:.5f}" for v in e])
            n += 1
            if n % 100 == 0:
                csv_file.flush()
                print(f"  [{n:6d} samples] t={t:7.1f} s  target={target:6.2f} mm  "
                      f"Bx={b[0]:8.4f}  By={b[1]:8.4f}  Bz={b[2]:8.4f} mT")

    def command_loop():
        while not stop.is_set():
            try:
                cmd = input().strip()
            except (EOFError, KeyboardInterrupt):
                stop.set()
                break
            if not cmd:
                continue
            if cmd.lower() in ("q", "quit", "exit"):
                stop.set()
                break
            # Normalize whitespace around commas (e.g. "m, 20, 0.01" -> "m,20,0.01")
            parts = [p.strip() for p in cmd.split(",")]
            cmd_norm = ",".join(parts)
            low = parts[0].lower()
            if low == "m":
                if args.sample_while_moving:
                    dt = parts[2] if len(parts) >= 3 and parts[2] else f"{args.move_dt:g}"
                    cmd_norm = f"mv,{parts[1]},{dt}" if len(parts) >= 2 else cmd_norm
                    print(f"  -> sending '{cmd_norm}' (sampling every {dt} s while moving)")
                elif len(parts) >= 3:
                    try:
                        val = float(parts[2])
                        if 0.0 < val < 0.1:
                            cmd_norm = f"mv,{parts[1]},{parts[2]}"
                            print(f"  -> sending '{cmd_norm}' (sampling every {parts[2]} s while moving)")
                    except ValueError:
                        pass
                elif len(parts) == 2:
                    cmd_norm = f"m,{parts[1]},{args.duration:g}"
                    print(f"  -> sending '{cmd_norm}' (records {args.duration:g} s after settling)")
            try:
                ser.write((cmd_norm + "\n").encode("utf-8"))
            except Exception as exc:
                print(f"[SERIAL WARN] {exc}")

    rx_thread = threading.Thread(target=reader_loop, daemon=True)
    tx_thread = threading.Thread(target=command_loop, daemon=True)
    rx_thread.start()
    tx_thread.start()

    plt.ion()
    fig, axes, raw_lines, ema_lines = make_figure(args.alpha, f"7Semi MLX90393 live output ({args.port})")
    plt.show(block=False)
    drawn = [0, []]

    try:
        while not stop.is_set() and plt.fignum_exists(fig.number):
            update_figure(axes, raw_lines, ema_lines, buf.snapshot(), args.window, drawn)
            fig.canvas.draw_idle()
            plt.pause(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        print("\n[CLOSING] Stopping motor ('x') and closing serial port...")
        try:
            ser.write(b"x\n")
            time.sleep(0.2)
        except Exception:
            pass
        rx_thread.join(timeout=1.0)
        ser.close()
        csv_file.close()

    if not buf.records:
        os.remove(csv_path)
        print("[DONE] No samples recorded; empty CSV removed.")
        return

    update_figure(axes, raw_lines, ema_lines, buf.snapshot(), None, drawn)  # full-session view
    fig.savefig(png_path, dpi=150)
    print(f"[DONE] Saved {len(buf.records)} samples to {csv_path}")
    print(f"[SAVED] Plot -> {png_path}")
    print_segment_stats(buf.records)

    if plt.fignum_exists(fig.number):
        plt.ioff()
        plt.show()


def run_offline(csv_path: str, args):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("[ERROR] Missing packages. Run: pip install numpy matplotlib")
        return

    buf = SeriesBuffer(args.alpha)
    with open(csv_path, "r", newline="", encoding="utf-8") as f:
        for idx, r in enumerate(csv.DictReader(f)):
            try:
                # CSVs from log_and_fit.py have no host time; assume the firmware's 100 Hz rate
                t = float(r["host_time_s"]) if "host_time_s" in r else idx * 0.01
                target = float(r["target_mm"])
                b = [float(r["Bx_mT"]), float(r["By_mT"]), float(r["Bz_mT"])]
            except (KeyError, ValueError):
                continue
            buf.add(t, target, b)

    if not buf.records:
        print(f"[INFO] No usable samples in {csv_path}")
        return

    fig, axes, raw_lines, ema_lines = make_figure(args.alpha, f"7Semi MLX90393 output ({os.path.basename(csv_path)})")
    update_figure(axes, raw_lines, ema_lines, buf.snapshot(), None, [0, []])
    png_path = os.path.splitext(csv_path)[0] + "_plot.png"
    fig.savefig(png_path, dpi=150)
    print(f"[SAVED] Plot -> {png_path}")
    print_segment_stats(buf.records)
    plt.show()


def main():
    parser = argparse.ArgumentParser(description="7Semi MLX90393 live monitor with EMA filter")
    parser.add_argument("--port", help="Serial COM port (e.g., COM3)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--alpha", type=float, default=0.15, help="EMA coefficient (default: 0.15)")
    parser.add_argument("--duration", type=float, default=10.0,
                        help="Recording time in s used when 'm,<mm>' has no duration (default: 10)")
    parser.add_argument("--sample-while-moving", action="store_true",
                        help="Make 'm,<mm>[,dt]' sample during the move instead of after settling")
    parser.add_argument("--move-dt", type=float, default=0.01,
                        help="Default sampling interval in s for --sample-while-moving (default: 0.01)")
    parser.add_argument("--window", type=float, default=None,
                        help="Show only the last N seconds in the live plot (default: whole session)")
    parser.add_argument("--outdir", default="calibration_data", help="Output folder for CSV & plots")
    parser.add_argument("--plot", help="Re-plot a CSV saved by this script instead of connecting")
    args = parser.parse_args()

    if args.plot:
        run_offline(args.plot, args)
    elif args.port:
        run_live(args)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
