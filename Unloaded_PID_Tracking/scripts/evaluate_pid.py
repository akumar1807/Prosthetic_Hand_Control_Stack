import os
import time
import serial
import numpy as np
import pandas as pd
import control as ct
import matplotlib.pyplot as plt

# ==========================================
# CONFIGURATION
# ==========================================
PORT = "COM3"           # Update to your ESP32 serial port
BAUD = 115200
SINE_FREQ_HZ = 0.5      # Must match SINE_FREQ_HZ in include/config.h
DATA_DIR = "data"
os.makedirs(DATA_DIR, exist_ok=True)

DEFAULT_GAINS = {"Kp": 3.0, "Ki": 0.03, "Kd": 0.05}


def set_pid_gains(ser, kp, ki, kd):
    """Send live PID gains to ESP32 and read ACK/GAINS confirmation."""
    ser.reset_input_buffer()
    ser.write(f"g,{kp:.4f},{ki:.4f},{kd:.4f}\n".encode())

    responses = []
    t0 = time.time()
    while time.time() - t0 < 0.5:
        if ser.in_waiting > 0:
            line = ser.readline().decode(errors="ignore").strip()
            if line:
                responses.append(line)
            if line.startswith("GAINS"):
                break
        else:
            time.sleep(0.01)
    return responses


def run_serial_capture(ser, cmd, timeout_idle=1.0):
    """Send a trigger command and collect CSV rows until 'END' or timeout."""
    ser.reset_input_buffer()
    ser.write(f"{cmd}\n".encode())

    rows = []
    last_rx = time.time()
    started = False

    while True:
        if ser.in_waiting > 0:
            line = ser.readline().decode(errors="ignore").strip()
            last_rx = time.time()

            if "END" in line:
                print(">>> Capture complete.")
                break
            if "ERROR" in line:
                print(f">>> Hardware fault: {line}")
                break

            parts = line.split(",")
            if len(parts) == 4:
                try:
                    t_s = float(parts[0]) / 1000.0
                    ref = float(parts[1])
                    act = float(parts[2])
                    curr = float(parts[3])
                    rows.append([t_s, ref, act, curr])
                    started = True
                    continue
                except ValueError:
                    pass

            if line:
                print(f"  [RAW] {line}")
        else:
            if started and (time.time() - last_rx) > timeout_idle:
                print(">>> Stream finished (idle timeout).")
                break
            if not started and (time.time() - last_rx) > 4.0:
                print(">>> Timeout: ESP32 did not respond.")
                break
            time.sleep(0.005)

    return pd.DataFrame(rows, columns=["time_s", "ref_deg", "act_deg", "current_A"])


# def compute_step_metrics(df):
#     t = df["time_s"].to_numpy()
#     ref = df["ref_deg"].iloc[-1]
#     y = df["act_deg"].to_numpy()

#     # Normalize direction so metrics work for positive or negative steps
#     sign = 1.0 if ref >= 0 else -1.0
#     y_norm = y * sign
#     target = abs(ref)

#     # Rise Time (10% to 90%)
#     idx_10 = np.where(y_norm >= 0.10 * target)[0]
#     idx_90 = np.where(y_norm >= 0.90 * target)[0]
#     rise_time = (t[idx_90[0]] - t[idx_10[0]]) if (len(idx_10) and len(idx_90)) else np.nan

#     # Overshoot (%)
#     peak = np.max(y_norm)
#     overshoot_pct = max(0.0, (peak - target) / target * 100.0) if target > 0 else 0.0

#     # Settling Time (within +/- 2% band)
#     out_of_band = np.where(np.abs(y_norm - target) > 0.02 * target)[0]
#     settling_time = t[out_of_band[-1]] if len(out_of_band) and out_of_band[-1] < len(t) - 1 else np.nan

#     # Steady-State Error (last 0.5 s)
#     ss_mask = t >= (t[-1] - 0.5)
#     sse = np.mean(np.abs(df["ref_deg"].to_numpy()[ss_mask] - y[ss_mask]))

#     return {
#         "Rise Time (s)": rise_time,
#         "Settling Time (s)": settling_time,
#         "Overshoot (%)": overshoot_pct,
#         "Steady-State Error (deg)": sse,
#     }

def compute_step_metrics(df):
    t = df["time_s"].to_numpy()
    y = df["act_deg"].to_numpy()
    target = float(df["ref_deg"].iloc[-1])

    # Works directly on raw experimental arrays (y, t)
    info = ct.step_info(y, T=t, yfinal=target, SettlingTimeThreshold=0.02)

    # Steady-state error (last 0.5 s) — step_info() does not return this directly
    ss_mask = t >= (t[-1] - 0.5)
    sse = float(np.mean(np.abs(df["ref_deg"].to_numpy()[ss_mask] - y[ss_mask])))

    return {
        "Rise Time (s)": info["RiseTime"],
        "Settling Time (s)": info["SettlingTime"],
        "Overshoot (%)": info["Overshoot"],
        "Peak (deg)": info["Peak"],
        "Peak Time (s)": info["PeakTime"],
        "Steady-State Error (deg)": sse,
    }


def compute_sine_metrics(df, freq_hz):
    # Discard the first cycle's startup transient
    steady = df[df["time_s"] >= (1.0 / freq_hz)]
    if steady.empty:
        steady = df

    err = steady["ref_deg"].to_numpy() - steady["act_deg"].to_numpy()
    amp_pp = steady["ref_deg"].max() - steady["ref_deg"].min()

    rmse = np.sqrt(np.mean(err ** 2))
    nrmse_pct = (rmse / amp_pp * 100.0) if amp_pp > 0 else np.nan
    mae = np.mean(np.abs(err))
    peak_err = np.max(np.abs(err))

    return {
        "RMSE (deg)": rmse,
        "Normalized RMSE (%)": nrmse_pct,
        "MAE (deg)": mae,
        "Peak Error (deg)": peak_err,
    }


def plot_results(datasets):
    # 1. Step Comparison Plot
    if "step_unloaded" in datasets or "step_loaded" in datasets:
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
        for key, label, color in [
            ("step_unloaded", "Unloaded", "tab:blue"),
            ("step_loaded", "Loaded", "tab:red"),
        ]:
            if key in datasets:
                df = datasets[key]
                ax1.plot(df["time_s"], df["act_deg"], label=label, color=color, lw=2)
                ax2.plot(df["time_s"], df["ref_deg"] - df["act_deg"], label=label, color=color, lw=1.5)

        ref_df = datasets.get("step_unloaded", datasets.get("step_loaded"))
        ax1.plot(ref_df["time_s"], ref_df["ref_deg"], "k--", label="Reference", lw=1.5)
        ax1.set_ylabel("Angle (deg)")
        ax1.set_title("PID Step Tracking: Unloaded vs. Loaded")
        ax1.grid(True)
        ax1.legend()

        ax2.axhline(0, color="k", lw=0.8, ls="--")
        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("Error (deg)")
        ax2.grid(True)
        plt.tight_layout()
        plt.savefig(os.path.join(DATA_DIR, "step_tracking_comparison.png"), dpi=300)

    # 2. Sinusoidal Comparison Plot
    if "sine_unloaded" in datasets or "sine_loaded" in datasets:
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
        for key, label, color in [
            ("sine_unloaded", "Unloaded", "tab:blue"),
            ("sine_loaded", "Loaded", "tab:red"),
        ]:
            if key in datasets:
                df = datasets[key]
                ax1.plot(df["time_s"], df["act_deg"], label=label, color=color, lw=2)
                ax2.plot(df["time_s"], df["ref_deg"] - df["act_deg"], label=label, color=color, lw=1.5)

        ref_df = datasets.get("sine_unloaded", datasets.get("sine_loaded"))
        ax1.plot(ref_df["time_s"], ref_df["ref_deg"], "k--", label="Reference", lw=1.5)
        ax1.set_ylabel("Angle (deg)")
        ax1.set_title(f"PID Sinusoidal Tracking ({SINE_FREQ_HZ} Hz): Unloaded vs. Loaded")
        ax1.grid(True)
        ax1.legend()

        ax2.axhline(0, color="k", lw=0.8, ls="--")
        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("Tracking Error (deg)")
        ax2.grid(True)
        plt.tight_layout()
        plt.savefig(os.path.join(DATA_DIR, "sine_tracking_comparison.png"), dpi=300)

    plt.show()


def run_parameter_sweep(ser):
    """Sweep Kp, Ki, or Kd across a range of values, run step cycles, and save two CSVs."""
    param_map = {"kp": "Kp", "p": "Kp", "ki": "Ki", "i": "Ki", "kd": "Kd", "d": "Kd"}
    param_raw = input("  Parameter to sweep (Kp / Ki / Kd): ").strip().lower()
    if param_raw not in param_map:
        print("  Invalid parameter. Please choose Kp, Ki, or Kd.")
        return

    swept_param = param_map[param_raw]

    mode = input("  Range mode — [1] Start / Stop / Step, [2] Comma-separated values [1]: ").strip() or "1"
    try:
        if mode == "1":
            start = float(input(f"  {swept_param} start: ").strip())
            stop = float(input(f"  {swept_param} stop (inclusive): ").strip())
            step = float(input(f"  {swept_param} step: ").strip())
            if start == stop:
                values = [round(start, 6)]
            else:
                if step == 0 or (stop - start) * step < 0:
                    print("  Invalid range: step must move from start toward stop.")
                    return
                n_steps = int(np.floor(round((stop - start) / step, 9))) + 1
                values = [round(start + i * step, 6) for i in range(n_steps)]
        elif mode == "2":
            raw_list = input(f"  Enter comma-separated {swept_param} values: ").strip()
            values = [round(float(v.strip()), 6) for v in raw_list.split(",") if v.strip()]
        else:
            print("  Invalid range mode.")
            return
    except ValueError:
        print("  Invalid numeric input.")
        return

    if not values:
        print("  No parameter values specified.")
        return

    fixed_gains = {}
    try:
        for p in ["Kp", "Ki", "Kd"]:
            if p != swept_param:
                default_val = DEFAULT_GAINS[p]
                raw_val = input(f"  Constant {p} [{default_val}]: ").strip()
                fixed_gains[p] = float(raw_val) if raw_val else default_val
    except ValueError:
        print("  Invalid numeric input for constant gain.")
        return

    tag = input("  Optional filename tag (press Enter for none): ").strip()
    suffix = f"_{tag}" if tag else ""
    responses_csv_path = os.path.join(DATA_DIR, f"sweep_{swept_param}{suffix}_step_responses.csv")
    metrics_csv_path = os.path.join(DATA_DIR, f"sweep_{swept_param}{suffix}_metrics.csv")

    print(f"\n>>> Starting {swept_param} sweep over {len(values)} value(s): {values}")
    fixed_str = ", ".join(f"{k}={v:.4f}" for k, v in fixed_gains.items())
    print(f">>> Constant gains: {fixed_str}")

    # Ensure motor starts at home (0 deg) before first trial
    print("\n>>> Homing motor to 0 deg before sweep...")
    set_pid_gains(ser, DEFAULT_GAINS["Kp"], DEFAULT_GAINS["Ki"], DEFAULT_GAINS["Kd"])
    run_serial_capture(ser, "r")
    time.sleep(0.5)

    response_dfs = []
    metrics_rows = []
    metric_keys = [
        "Rise Time (s)",
        "Settling Time (s)",
        "Overshoot (%)",
        "Peak (deg)",
        "Peak Time (s)",
        "Steady-State Error (deg)",
    ]

    for idx, val in enumerate(values, start=1):
        gains = dict(fixed_gains)
        gains[swept_param] = val
        kp, ki, kd = gains["Kp"], gains["Ki"], gains["Kd"]

        print(f"\n--- Trial {idx}/{len(values)}: {swept_param} = {val:.4f} (Kp={kp:.4f}, Ki={ki:.4f}, Kd={kd:.4f}) ---")
        resp = set_pid_gains(ser, kp, ki, kd)
        if resp:
            print("  [ESP32]", " | ".join(resp))
        time.sleep(0.2)

        df = run_serial_capture(ser, "s")
        if not df.empty:
            trial_df = df.copy()
            trial_df.insert(0, "Kd", kd)
            trial_df.insert(0, "Ki", ki)
            trial_df.insert(0, "Kp", kp)
            trial_df.insert(0, "param_value", val)
            trial_df.insert(0, "swept_param", swept_param)
            response_dfs.append(trial_df)

            try:
                metrics = compute_step_metrics(df)
            except Exception as exc:
                print(f"  [WARN] Could not compute step metrics for {swept_param}={val}: {exc}")
                metrics = {k: np.nan for k in metric_keys}

            metrics_rows.append(
                {
                    "swept_param": swept_param,
                    "param_value": val,
                    "Kp": kp,
                    "Ki": ki,
                    "Kd": kd,
                    **metrics,
                }
            )

            # Incrementally save both CSVs after each trial
            pd.concat(response_dfs, ignore_index=True).to_csv(responses_csv_path, index=False)
            pd.DataFrame(metrics_rows).to_csv(metrics_csv_path, index=False)
        else:
            print(f"  [WARN] Empty capture for {swept_param}={val}; skipping trial record.")

        # Return motor to 0 deg using safe nominal homing gains before next trial
        print(">>> Returning motor to 0 deg...")
        set_pid_gains(ser, DEFAULT_GAINS["Kp"], DEFAULT_GAINS["Ki"], DEFAULT_GAINS["Kd"])
        run_serial_capture(ser, "r")
        time.sleep(0.5)

    if response_dfs and metrics_rows:
        metrics_df = pd.DataFrame(metrics_rows)
        print("\n================ SWEEP SUMMARY ================")
        print(metrics_df.to_string(index=False))
        print(f"\nSaved step responses CSV : {responses_csv_path}")
        print(f"Saved step metrics CSV   : {metrics_csv_path}")
    else:
        print("\n>>> Sweep finished with no valid step response data recorded.")


def main():
    # print(f"Connecting to ESP32 on {PORT} at {BAUD} baud...")
    # ser = serial.Serial(PORT, BAUD, timeout=0.5)
    # time.sleep(2.0)
    # ser.reset_input_buffer()

    print(f"Connecting to ESP32 on {PORT} at {BAUD} baud...")
    ser = serial.Serial()
    ser.port = PORT
    ser.baudrate = BAUD
    ser.timeout = 0.5
    ser.dtr = False
    ser.rts = False
    ser.open()

    # Wait up to 5 seconds for ESP32 startup & ACS712 calibration
    print("Waiting for ESP32 startup/calibration...")
    t_boot = time.time()
    while time.time() - t_boot < 5.0:
        if ser.in_waiting > 0:
            boot_line = ser.readline().decode(errors="ignore").strip()
            if boot_line:
                print("  [ESP32]", boot_line)
            if "READY" in boot_line:
                break
        time.sleep(0.05)
    ser.reset_input_buffer()

    datasets = {}

    while True:
        print("\n--------------------------------------------")
        print("PID EVALUATION MENU:")
        print("  [1] Run Step Test (Unloaded)")
        print("  [2] Run Step Test (Loaded)")
        print("  [3] Run Sinusoidal Test (Unloaded)")
        print("  [4] Run Sinusoidal Test (Loaded)")
        print("  [5] Return Motor to Home (0 deg)")
        print("  [6] Zero Encoder at Current Position")
        print("  [7] Update PID Gains Live (Kp, Ki, Kd)")
        print("  [8] Sweep Single PID Parameter (Step Cycle -> 2 CSVs)")
        print("  [9] Compute Metrics, Save CSVs & Plot")
        choice = input("Select (1-9): ").strip()

        if choice in {"1", "2", "3", "4"}:
            mapping = {
                "1": ("step_unloaded", "s"),
                "2": ("step_loaded", "s"),
                "3": ("sine_unloaded", "w"),
                "4": ("sine_loaded", "w"),
            }
            name, cmd = mapping[choice]
            df = run_serial_capture(ser, cmd)
            if not df.empty:
                datasets[name] = df
                csv_path = os.path.join(DATA_DIR, f"{name}.csv")
                df.to_csv(csv_path, index=False)
                print(f"Saved {len(df)} samples to {csv_path}")

        elif choice == "5":
            print(">>> Returning to 0 deg...")
            run_serial_capture(ser, "r")

        elif choice == "6":
            ser.write(b"z\n")
            time.sleep(0.2)
            print(">>>", ser.readline().decode(errors="ignore").strip())

        elif choice == "7":
            kp = float(input("  Kp: "))
            ki = float(input("  Ki: "))
            kd = float(input("  Kd: "))
            resp = set_pid_gains(ser, kp, ki, kd)
            print(">>>", " | ".join(resp) if resp else "No response")

        elif choice == "8":
            run_parameter_sweep(ser)

        elif choice == "9":
            break
        else:
            print("Invalid option.")

    ser.close()

    print("\n================ PERFORMANCE METRICS ================")
    for key in ["step_unloaded", "step_loaded"]:
        if key in datasets:
            metrics = compute_step_metrics(datasets[key])
            print(f"\n{key.upper()}:")
            for k, v in metrics.items():
                print(f"  {k:<26}: {v:.3f}")

    for key in ["sine_unloaded", "sine_loaded"]:
        if key in datasets:
            metrics = compute_sine_metrics(datasets[key], SINE_FREQ_HZ)
            print(f"\n{key.upper()}:")
            for k, v in metrics.items():
                print(f"  {k:<26}: {v:.3f}")

    if datasets:
        plot_results(datasets)


if __name__ == "__main__":
    main()