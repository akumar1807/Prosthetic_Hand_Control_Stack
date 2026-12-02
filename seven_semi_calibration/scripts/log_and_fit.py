#!/usr/bin/env python3
"""
Serial logger & calibration curve-fitter for 7Semi TMAG5273A1 calibration.

Usage:
  1) Live Serial CLI + automatic CSV logging + auto curve-fit on exit:
       python scripts/log_and_fit.py --port COM5

  2) Fit & plot an existing CSV log:
       python scripts/log_and_fit.py --fit calibration_data/calib_20261201_163000.csv

Dependencies:
  pip install pyserial numpy matplotlib
"""

import argparse
import csv
import os
import sys
import threading
import time
from datetime import datetime


CSV_COLUMNS = [
    "cycle", "step_idx", "dir", "target_mm", "encoder_mm", "caliper_mm",
    "target_deg", "actual_deg", "current_A", "Bx_mT", "By_mT", "Bz_mT",
    "Bmag_mT", "sample_idx", "temp_C", "settled", "saturated"
]


def fit_and_plot(csv_path: str) -> None:
    try:
        import numpy as np
        import matplotlib.pyplot as plt
    except ImportError:
        print("[WARN] Install numpy and matplotlib (`pip install numpy matplotlib`) to run curve fitting.")
        return

    rows = []
    with open(csv_path, "r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(r)

    if len(rows) < 4:
        print(f"[INFO] Need at least 4 data points to fit calibration curve (found {len(rows)} in {csv_path}).")
        return

    # Use caliper_mm as displacement ground truth (defaults to encoder_mm in auto mode)
    x_mm = np.array([float(r["caliper_mm"]) for r in rows])
    dirs = np.array([r["dir"].strip() for r in rows])
    channels = {
        "Bx_mT": np.array([float(r["Bx_mT"]) for r in rows]),
        "By_mT": np.array([float(r["By_mT"]) for r in rows]),
        "Bz_mT": np.array([float(r["Bz_mT"]) for r in rows]),
        "Bmag_mT": np.array([float(r["Bmag_mT"]) for r in rows]),
    }

    # Select channel with highest absolute Spearman/Pearson correlation & dynamic range
    best_ch = max(
        channels.keys(),
        key=lambda k: abs(np.corrcoef(x_mm, channels[k])[0, 1]) if np.std(channels[k]) > 1e-4 else 0.0,
    )
    b_val = channels[best_ch]

    deg = 3 if len(rows) >= 5 else 2
    coeffs = np.polyfit(b_val, x_mm, deg=deg)
    x_pred = np.polyval(coeffs, b_val)

    residuals = x_mm - x_pred
    rmse_mm = float(np.sqrt(np.mean(residuals ** 2)))
    max_err_mm = float(np.max(np.abs(residuals)))
    ss_res = float(np.sum(residuals ** 2))
    ss_tot = float(np.sum((x_mm - np.mean(x_mm)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 0 else 0.0

    print("\n" + "=" * 64)
    print(f"CALIBRATION FIT SUMMARY ({os.path.basename(csv_path)})")
    print("=" * 64)
    print(f"Selected Sensor Channel : {best_ch} (span: {b_val.min():.3f} to {b_val.max():.3f} mT)")
    print(f"Polynomial Degree       : {deg}")
    print(f"R^2                     : {r2:.5f}")
    print(f"RMSE                    : {rmse_mm:.3f} mm")
    print(f"Max Absolute Error      : {max_err_mm:.3f} mm")

    # Estimate FWD vs REV hysteresis at matching target_mm steps
    targets = np.array([round(float(r["target_mm"]), 2) for r in rows])
    hyst_diffs = []
    for t in np.unique(targets):
        fwd_mask = (targets == t) & (dirs == "FWD")
        rev_mask = (targets == t) & (dirs == "REV")
        if np.any(fwd_mask) and np.any(rev_mask):
            b_fwd = np.mean(b_val[fwd_mask])
            b_rev = np.mean(b_val[rev_mask])
            hyst_diffs.append(abs(np.polyval(coeffs, b_fwd) - np.polyval(coeffs, b_rev)))
    if hyst_diffs:
        print(f"Max FWD/REV Hysteresis  : {max(hyst_diffs):.3f} mm (mean: {np.mean(hyst_diffs):.3f} mm)")

    print("\nReady-to-paste C++ snippet for BTP firmware:")
    if deg == 3:
        c3, c2, c1, c0 = coeffs
        print(f"float estimateTravelMM(float {best_ch}) {{")
        print(f"  const float b = {best_ch};")
        print(f"  return ({c3:.6e}f * b * b * b) + ({c2:.6e}f * b * b) + ({c1:.6e}f * b) + ({c0:.6e}f);")
        print("}")
    else:
        c2, c1, c0 = coeffs
        print(f"float estimateTravelMM(float {best_ch}) {{")
        print(f"  const float b = {best_ch};")
        print(f"  return ({c2:.6e}f * b * b) + ({c1:.6e}f * b) + ({c0:.6e}f);")
        print("}")
    print("=" * 64 + "\n")

    # Plot 1: All Hall channels vs displacement | Plot 2: Inverse calibration curve + hysteresis
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

    order = np.argsort(x_mm)
    for name, arr in channels.items():
        ax1.plot(x_mm[order], arr[order], "o-", alpha=0.8, label=name)
    ax1.set_xlabel("Compliant Element Travel (mm)")
    ax1.set_ylabel("Magnetic Field (mT)")
    ax1.set_title("7Semi TMAG5273A1 Output vs. Travel")
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    fwd = dirs == "FWD"
    rev = dirs == "REV"
    other = ~(fwd | rev)
    if np.any(fwd):
        ax2.scatter(b_val[fwd], x_mm[fwd], marker="^", s=55, label="Forward (0 -> max)")
    if np.any(rev):
        ax2.scatter(b_val[rev], x_mm[rev], marker="v", s=55, label="Reverse (max -> 0)")
    if np.any(other):
        ax2.scatter(b_val[other], x_mm[other], marker="o", s=50, label="Measured")

    b_grid = np.linspace(b_val.min(), b_val.max(), 200)
    ax2.plot(b_grid, np.polyval(coeffs, b_grid), "k--", lw=1.8,
             label=f"Poly deg-{deg} (RMSE={rmse_mm:.2f} mm, $R^2$={r2:.4f})")
    ax2.set_xlabel(f"Selected Channel: {best_ch}")
    ax2.set_ylabel("Compliant Element Travel (mm)")
    ax2.set_title("Inverse Calibration Curve & Hysteresis")
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    plt.tight_layout()
    plot_path = os.path.splitext(csv_path)[0] + "_plot.png"
    plt.savefig(plot_path, dpi=150)
    print(f"[SAVED] Calibration plot -> {plot_path}")
    plt.show()


def run_serial_session(port: str, baud: int, out_dir: str) -> None:
    try:
        import serial
    except ImportError:
        print("[ERROR] pyserial not installed. Run: pip install pyserial")
        sys.exit(1)

    os.makedirs(out_dir, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(out_dir, f"calib_{stamp}.csv")

    ser = serial.Serial(port, baud, timeout=0.1)
    print(f"[CONNECTED] {port} @ {baud} baud")
    print(f"[LOGGING]   DATA rows -> {csv_path}")
    print("[TIP]       Type ESP32 commands ('z', 'r', 's', 'p', 'n,4.9', 'x') and press Enter. Ctrl+C to finish & fit.\n")

    stop_event = threading.Event()
    row_count = 0

    csv_file = open(csv_path, "w", newline="", encoding="utf-8")
    writer = csv.writer(csv_file)
    writer.writerow(CSV_COLUMNS)
    csv_file.flush()

    def reader_loop():
        nonlocal row_count
        while not stop_event.is_set():
            try:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                if line.startswith("DATA,"):
                    parts = line.split(",")[1:]
                    if len(parts) == len(CSV_COLUMNS):
                        writer.writerow(parts)
                        csv_file.flush()
                        row_count += 1
                    print(f"  [CSV #{row_count:02d}] {line}")
                elif line.startswith("HEADER,"):
                    print(f"  {line}")
                else:
                    print(line)
            except Exception as exc:
                if not stop_event.is_set():
                    print(f"[SERIAL WARN] {exc}")
                break

    rx_thread = threading.Thread(target=reader_loop, daemon=True)
    rx_thread.start()

    try:
        while True:
            cmd = input()
            ser.write((cmd.strip() + "\n").encode("utf-8"))
    except (KeyboardInterrupt, EOFError):
        print("\n[CLOSING] Stopping motor ('x') and closing serial port...")
        try:
            ser.write(b"x\n")
            time.sleep(0.2)
        except Exception:
            pass
    finally:
        stop_event.set()
        rx_thread.join(timeout=1.0)
        ser.close()
        csv_file.close()

    if row_count > 0:
        print(f"[DONE] Saved {row_count} calibration points to {csv_path}")
        fit_and_plot(csv_path)
    else:
        os.remove(csv_path)
        print("[DONE] No DATA rows recorded; empty CSV removed.")


def main():
    parser = argparse.ArgumentParser(description="7Semi TMAG5273A1 Calibration Logger & Curve Fitter")
    parser.add_argument("--port", help="Serial COM port (e.g., COM5)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--outdir", default="calibration_data", help="Output folder for CSV & plots")
    parser.add_argument("--fit", help="Path to an existing CSV file to fit & plot offline")
    args = parser.parse_args()

    if args.fit:
        fit_and_plot(args.fit)
    elif args.port:
        run_serial_session(args.port, args.baud, args.outdir)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
