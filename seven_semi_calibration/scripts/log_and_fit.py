#!/usr/bin/env python3
"""
Serial logger & calibration curve-fitter for 7Semi MLX90393 whiffletree calibration.

Usage:
  1) Live Serial CLI + automatic CSV logging + auto curve-fit on exit:
       python scripts/log_and_fit.py --port COM3

  2) Fit & plot an existing CSV log:
       python scripts/log_and_fit.py --fit calibration_data/07_12/calib_20261207_221215.csv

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

CH_NAMES = ["Bx_mT", "By_mT", "Bz_mT", "Bmag_mT"]
CH_COLORS = {
    "Bx_mT": "tab:blue",
    "By_mT": "tab:orange",
    "Bz_mT": "tab:green",
    "Bmag_mT": "tab:red",
}


def _group_raw_steps(rows):
    """Group consecutive raw samples belonging to the same calibration step/hold."""
    groups = []
    cur_key = None
    prev_sidx = None
    cur_rows = []

    for r in rows:
        key = (
            r.get("cycle", "0").strip(),
            r.get("step_idx", "0").strip(),
            r.get("dir", "").strip(),
            round(float(r["target_mm"]), 3),
        )
        try:
            sidx = int(float(r.get("sample_idx", 0)))
        except ValueError:
            sidx = 0

        new_group = (
            (cur_key is None)
            or (key != cur_key)
            or (prev_sidx is not None and sidx <= prev_sidx and sidx == 0)
        )
        if new_group:
            if cur_rows:
                groups.append(cur_rows)
            cur_rows = [r]
            cur_key = key
        else:
            cur_rows.append(r)
        prev_sidx = sidx

    if cur_rows:
        groups.append(cur_rows)
    return groups


def _aggregate_direction_by_target(groups, direction: str, np):
    """Aggregate all raw samples for a given direction ('FWD' or 'REV') grouped by target_mm."""
    by_target = {}
    for g in groups:
        d = g[0]["dir"].strip().upper()
        if d != direction:
            continue
        t = round(float(g[0]["target_mm"]), 3)
        by_target.setdefault(t, []).extend(g)

    sorted_targets = sorted(by_target.keys())
    if not sorted_targets:
        return None

    out = {
        "targets": np.array(sorted_targets, dtype=float),
        "x_mm": np.array([np.mean([float(r["caliper_mm"]) for r in by_target[t]]) for t in sorted_targets]),
        "x_std": np.array([np.std([float(r["caliper_mm"]) for r in by_target[t]]) for t in sorted_targets]),
        "counts": np.array([len(by_target[t]) for t in sorted_targets], dtype=int),
        "mean": {},
        "std": {},
    }
    for ch in CH_NAMES:
        out["mean"][ch] = np.array([np.mean([float(r[ch]) for r in by_target[t]]) for t in sorted_targets])
        out["std"][ch] = np.array([np.std([float(r[ch]) for r in by_target[t]]) for t in sorted_targets])
    return out


def _append_turnaround_point(rev_agg, fwd_agg, np):
    """Include the shared turnaround peak (max target_mm) at the top of REV if not sampled twice."""
    if rev_agg is None or fwd_agg is None:
        return rev_agg
    t_max = fwd_agg["targets"][-1]
    if t_max in set(np.round(rev_agg["targets"], 3)):
        return rev_agg

    idx = len(fwd_agg["targets"]) - 1
    out = {
        "targets": np.append(rev_agg["targets"], t_max),
        "x_mm": np.append(rev_agg["x_mm"], fwd_agg["x_mm"][idx]),
        "x_std": np.append(rev_agg["x_std"], fwd_agg["x_std"][idx]),
        "counts": np.append(rev_agg["counts"], fwd_agg["counts"][idx]),
        "mean": {},
        "std": {},
    }
    for ch in CH_NAMES:
        out["mean"][ch] = np.append(rev_agg["mean"][ch], fwd_agg["mean"][ch][idx])
        out["std"][ch] = np.append(rev_agg["std"][ch], fwd_agg["std"][ch][idx])
    return out


def _fit_poly(b_arr, x_arr, np):
    deg = 3 if len(x_arr) >= 5 else 2
    coeffs = np.polyfit(b_arr, x_arr, deg=deg)
    pred = np.polyval(coeffs, b_arr)
    res = x_arr - pred
    rmse = float(np.sqrt(np.mean(res ** 2)))
    max_err = float(np.max(np.abs(res)))
    ss_res = float(np.sum(res ** 2))
    ss_tot = float(np.sum((x_arr - np.mean(x_arr)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 0 else 0.0
    return deg, coeffs, rmse, max_err, r2


def _format_cpp_func(func_name: str, var_name: str, deg: int, coeffs) -> str:
    lines = [f"float {func_name}(float {var_name}) {{", f"  const float b = {var_name};"]
    if deg == 3:
        c3, c2, c1, c0 = coeffs
        lines.append(f"  return ({c3:.6e}f * b * b * b) + ({c2:.6e}f * b * b) + ({c1:.6e}f * b) + ({c0:.6e}f);")
    else:
        c2, c1, c0 = coeffs
        lines.append(f"  return ({c2:.6e}f * b * b) + ({c1:.6e}f * b) + ({c0:.6e}f);")
    lines.append("}")
    return "\n".join(lines)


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

    groups = _group_raw_steps(rows)
    if len(groups) < 4:
        print(f"[INFO] Need at least 4 distinct steps to fit calibration curve (found {len(groups)} steps / {len(rows)} raw rows).")
        return

    x_all = np.array([np.mean([float(r["caliper_mm"]) for r in g]) for g in groups])
    dirs_all = np.array([g[0]["dir"].strip().upper() for g in groups])
    counts_all = np.array([len(g) for g in groups])
    ch_all = {ch: np.array([np.mean([float(r[ch]) for r in g]) for g in groups]) for ch in CH_NAMES}
    ch_std_all = {ch: np.array([np.std([float(r[ch]) for r in g]) for g in groups]) for ch in CH_NAMES}

    best_ch = max(
        CH_NAMES,
        key=lambda k: abs(np.corrcoef(x_all, ch_all[k])[0, 1]) if np.std(ch_all[k]) > 1e-4 else 0.0,
    )

    fwd_agg = _aggregate_direction_by_target(groups, "FWD", np)
    rev_agg_raw = _aggregate_direction_by_target(groups, "REV", np)
    rev_agg = _append_turnaround_point(rev_agg_raw, fwd_agg, np)
    has_both_dirs = (fwd_agg is not None) and (rev_agg_raw is not None)

    print("\n" + "=" * 78)
    print(f"WHIFFLETREE CALIBRATION FIT SUMMARY ({os.path.basename(csv_path)})")
    print("=" * 78)
    print(f"Averaged Steps          : {len(groups)} steps (from {len(rows)} raw samples)")
    print(f"Selected Sensor Channel : {best_ch} (span: {ch_all[best_ch].min():.3f} to {ch_all[best_ch].max():.3f} mT)")

    fwd_fit = None
    rev_fit = None
    single_fit = None

    if fwd_agg is not None and len(fwd_agg["x_mm"]) >= 4:
        fwd_fit = _fit_poly(fwd_agg["mean"][best_ch], fwd_agg["x_mm"], np)
        deg_f, _, rmse_f, max_f, r2_f = fwd_fit
        print(f"Forward Fit (deg-{deg_f})     : R^2 = {r2_f:.5f} | RMSE = {rmse_f:.3f} mm | Max Err = {max_f:.3f} mm")

    if rev_agg is not None and len(rev_agg["x_mm"]) >= 4:
        rev_fit = _fit_poly(rev_agg["mean"][best_ch], rev_agg["x_mm"], np)
        deg_r, _, rmse_r, max_r, r2_r = rev_fit
        print(f"Reverse Fit (deg-{deg_r})     : R^2 = {r2_r:.5f} | RMSE = {rmse_r:.3f} mm | Max Err = {max_r:.3f} mm")

    if fwd_fit is None and rev_fit is None:
        single_fit = _fit_poly(ch_all[best_ch], x_all, np)
        deg_s, _, rmse_s, max_s, r2_s = single_fit
        print(f"Combined Fit (deg-{deg_s})    : R^2 = {r2_s:.5f} | RMSE = {rmse_s:.3f} mm | Max Err = {max_s:.3f} mm")

    # Compute point-by-point FWD - REV hysteresis at matching target_mm steps
    hyst_targets = []
    hyst_x_mid = []
    hyst_dx = []
    hyst_db = {ch: [] for ch in CH_NAMES}
    hyst_db_err = {ch: [] for ch in CH_NAMES}
    hyst_db_interp = {ch: [] for ch in CH_NAMES}

    if has_both_dirs:
        fwd_map = {round(t, 3): i for i, t in enumerate(fwd_agg["targets"])}
        rev_map = {round(t, 3): i for i, t in enumerate(rev_agg["targets"])}
        common_targets = sorted(set(fwd_map.keys()) & set(rev_map.keys()))

        # Sort FWD and REV by true displacement for position-matched interpolation
        f_ord = np.argsort(fwd_agg["x_mm"])
        r_ord = np.argsort(rev_agg["x_mm"])

        for t in common_targets:
            fi = fwd_map[t]
            ri = rev_map[t]
            xf = fwd_agg["x_mm"][fi]
            xr = rev_agg["x_mm"][ri]
            xm = 0.5 * (xf + xr)
            hyst_targets.append(t)
            hyst_x_mid.append(xm)
            hyst_dx.append(xf - xr)
            for ch in CH_NAMES:
                bf = fwd_agg["mean"][ch][fi]
                br = rev_agg["mean"][ch][ri]
                sf = fwd_agg["std"][ch][fi]
                sr = rev_agg["std"][ch][ri]
                hyst_db[ch].append(bf - br)
                hyst_db_err[ch].append(float(np.hypot(sf, sr)))

                # Also compute B_fwd(xm) - B_rev(xm) interpolated at the exact same displacement xm
                bf_i = float(np.interp(xm, fwd_agg["x_mm"][f_ord], fwd_agg["mean"][ch][f_ord]))
                br_i = float(np.interp(xm, rev_agg["x_mm"][r_ord], rev_agg["mean"][ch][r_ord]))
                hyst_db_interp[ch].append(bf_i - br_i)

        hyst_targets = np.array(hyst_targets)
        hyst_x_mid = np.array(hyst_x_mid)
        hyst_dx = np.array(hyst_dx)
        for ch in CH_NAMES:
            hyst_db[ch] = np.array(hyst_db[ch])
            hyst_db_err[ch] = np.array(hyst_db_err[ch])
            hyst_db_interp[ch] = np.array(hyst_db_interp[ch])

        max_db_step = float(np.max(np.abs(hyst_db[best_ch])))
        mean_db_step = float(np.mean(np.abs(hyst_db[best_ch])))
        max_db_pos = float(np.max(np.abs(hyst_db_interp[best_ch])))
        print(f"Hysteresis ({best_ch}, step) : max |FWD - REV| = {max_db_step:.4f} mT (mean: {mean_db_step:.4f} mT)")
        print(f"Hysteresis ({best_ch}, @x)   : max |B_fwd(x) - B_rev(x)| = {max_db_pos:.4f} mT (at matched disp)")

        print("\nPoint-by-Point Hysteresis Table (FWD - REV at each step):")
        print(f"{'tgt_mm':>7} {'x_fwd':>7} {'x_rev':>7} {'dBx_mT':>9} {'dBy_mT':>9} {'dBz_mT':>9} {'d|B|_mT':>9} {'dB_sel@x':>9}")
        for i, t in enumerate(hyst_targets):
            fi = fwd_map[round(t, 3)]
            ri = rev_map[round(t, 3)]
            print(f"{t:>7.2f} {fwd_agg['x_mm'][fi]:>7.3f} {rev_agg['x_mm'][ri]:>7.3f} "
                  f"{hyst_db['Bx_mT'][i]:>+9.4f} {hyst_db['By_mT'][i]:>+9.4f} "
                  f"{hyst_db['Bz_mT'][i]:>+9.4f} {hyst_db['Bmag_mT'][i]:>+9.4f} "
                  f"{hyst_db_interp[best_ch][i]:>+9.4f}")
    else:
        print("\nPer-Step Averaged Table:")
        print(f"{'dir':>4} {'disp_mm':>8} {'N':>5} {'Bx_mean':>9} {'By_mean':>9} {'Bz_mean':>9} {'|B|_mean':>9} {'sel_std':>8}")
        for i in range(len(groups)):
            print(f"{dirs_all[i]:>4} {x_all[i]:>8.3f} {counts_all[i]:>5d} "
                  f"{ch_all['Bx_mT'][i]:>9.4f} {ch_all['By_mT'][i]:>9.4f} "
                  f"{ch_all['Bz_mT'][i]:>9.4f} {ch_all['Bmag_mT'][i]:>9.4f} {ch_std_all[best_ch][i]:>8.4f}")

    print("\nReady-to-paste C++ snippets for BTP firmware:")
    if fwd_fit is not None:
        print(_format_cpp_func("estimateTravelFwdMM", best_ch, fwd_fit[0], fwd_fit[1]))
    if rev_fit is not None:
        print(_format_cpp_func("estimateTravelRevMM", best_ch, rev_fit[0], rev_fit[1]))
    if single_fit is not None:
        print(_format_cpp_func("estimateTravelMM", best_ch, single_fit[0], single_fit[1]))
    print("=" * 78 + "\n")

    # Build figure: 3 panels when both FWD & REV exist, 2 panels otherwise
    if has_both_dirs:
        fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(18, 5.5))
    else:
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
        ax3 = None

    # --- Subplot 1: Separate Forward and Reverse curves for all Hall channels ---
    if has_both_dirs:
        f_ord = np.argsort(fwd_agg["x_mm"])
        r_ord = np.argsort(rev_agg["x_mm"])
        for ch in CH_NAMES:
            c = CH_COLORS[ch]
            short = ch.replace("_mT", "")
            ax1.errorbar(
                fwd_agg["x_mm"][f_ord], fwd_agg["mean"][ch][f_ord], yerr=fwd_agg["std"][ch][f_ord],
                color=c, ls="-", marker="^", ms=5, capsize=2, alpha=0.9, label=f"{short} FWD",
            )
            ax1.errorbar(
                rev_agg["x_mm"][r_ord], rev_agg["mean"][ch][r_ord], yerr=rev_agg["std"][ch][r_ord],
                color=c, ls="--", marker="v", ms=5, capsize=2, alpha=0.75, label=f"{short} REV",
            )
    else:
        ord_all = np.argsort(x_all)
        for ch in CH_NAMES:
            ax1.errorbar(
                x_all[ord_all], ch_all[ch][ord_all], yerr=ch_std_all[ch][ord_all],
                color=CH_COLORS[ch], fmt="o-", capsize=3, alpha=0.85, label=ch,
            )

    ax1.set_xlabel("Whiffletree Displacement (mm)")
    ax1.set_ylabel("Averaged Magnetic Field (mT)")
    ax1.set_title("7Semi MLX90393 Output vs. Displacement (FWD vs. REV)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(ncol=2 if has_both_dirs else 1, fontsize=8)

    # --- Subplot 2: Separate Forward & Reverse Inverse Calibration Curves ---
    if fwd_agg is not None:
        bf = fwd_agg["mean"][best_ch]
        xf = fwd_agg["x_mm"]
        sf = fwd_agg["std"][best_ch]
        ax2.errorbar(bf, xf, xerr=sf, fmt="^", color="tab:blue", ms=6, capsize=3, label="Forward data (mean ±1σ)")
        if fwd_fit is not None:
            b_grid_f = np.linspace(bf.min(), bf.max(), 200)
            ax2.plot(
                b_grid_f, np.polyval(fwd_fit[1], b_grid_f), "-", color="tab:blue", lw=1.8,
                label=f"FWD poly-{fwd_fit[0]} (RMSE={fwd_fit[2]:.2f} mm, $R^2$={fwd_fit[4]:.4f})",
            )

    if rev_agg is not None and rev_agg_raw is not None:
        # Plot pure REV markers from rev_agg_raw, fit line over full rev_agg domain
        br_pts = rev_agg_raw["mean"][best_ch]
        xr_pts = rev_agg_raw["x_mm"]
        sr_pts = rev_agg_raw["std"][best_ch]
        ax2.errorbar(br_pts, xr_pts, xerr=sr_pts, fmt="v", color="tab:orange", ms=6, capsize=3, label="Reverse data (mean ±1σ)")
        if rev_fit is not None:
            br_full = rev_agg["mean"][best_ch]
            b_grid_r = np.linspace(br_full.min(), br_full.max(), 200)
            ax2.plot(
                b_grid_r, np.polyval(rev_fit[1], b_grid_r), "--", color="tab:orange", lw=1.8,
                label=f"REV poly-{rev_fit[0]} (RMSE={rev_fit[2]:.2f} mm, $R^2$={rev_fit[4]:.4f})",
            )

    if single_fit is not None:
        b_all = ch_all[best_ch]
        ax2.errorbar(b_all, x_all, xerr=ch_std_all[best_ch], fmt="o", color="tab:blue", ms=6, capsize=3, label="Measured (mean ±1σ)")
        b_grid_s = np.linspace(b_all.min(), b_all.max(), 200)
        ax2.plot(
            b_grid_s, np.polyval(single_fit[1], b_grid_s), "k--", lw=1.8,
            label=f"Poly-{single_fit[0]} (RMSE={single_fit[2]:.2f} mm, $R^2$={single_fit[4]:.4f})",
        )

    ax2.set_xlabel(f"Averaged {best_ch}")
    ax2.set_ylabel("Whiffletree Displacement (mm)")
    ax2.set_title("Separate Inverse Calibration Curves (FWD & REV)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8)

    # --- Subplot 3: Hysteresis Curve (FWD - REV difference at each step) ---
    if ax3 is not None and len(hyst_targets) > 0:
        ax3.axhline(0.0, color="black", lw=0.9, ls=":", alpha=0.7)
        for ch in CH_NAMES:
            short = ch.replace("_mT", "")
            ax3.errorbar(
                hyst_targets, hyst_db[ch], yerr=hyst_db_err[ch],
                color=CH_COLORS[ch], fmt="o-", ms=4.5, capsize=2, alpha=0.85,
                label=f"Δ{short} (at target step)",
            )
        # Overlay position-interpolated hysteresis for the primary channel so mechanical lag vs magnetic hysteresis is clear
        short_best = best_ch.replace("_mT", "")
        ax3.plot(
            hyst_x_mid, hyst_db_interp[best_ch], "k--", lw=1.5, alpha=0.8,
            label=f"Δ{short_best} (interp at same disp)",
        )
        ax3.set_xlabel("Displacement Step (mm)")
        ax3.set_ylabel("Hysteresis: Forward − Reverse (mT)")
        ax3.set_title("Hysteresis Curve (FWD − REV Difference)")
        ax3.grid(True, alpha=0.3)
        ax3.legend(fontsize=8)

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
    print("[TIP]       Type ESP32 commands ('t', 'zh', 'dur,3', 's,1,1', 'p,2', 'x') and press Enter. Ctrl+C to finish & fit.\n")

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
            cmd_norm = ",".join(p.strip() for p in cmd.split(","))
            ser.write((cmd_norm + "\n").encode("utf-8"))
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
    parser = argparse.ArgumentParser(description="7Semi MLX90393 Whiffletree Calibration Logger & Curve Fitter")
    parser.add_argument("--port", help="Serial COM port (e.g., COM3)")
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
