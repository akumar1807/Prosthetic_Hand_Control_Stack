# Closed-Loop PID Position Control & Tracking Evaluation (`Unloaded_PID_Tracking`)

## Overview & Purpose

This repository contains the embedded PlatformIO firmware (ESP32), automated Python data-logging and evaluation pipeline, and experimental tuning results for closed-loop angular position control of the **Waveshare DCGM-3865-12V-EN-240RPM** Permanent Magnet DC (PMDC) motor.

Developed as **Stage 1 (Motor Position Control)** for the **Underactuated Prosthetic Hand (BTP)** project, this suite systematically benchmarks **P**, **PD**, and **PID** controllers across a $2 \times 2$ experimental matrix—**Step vs. Sinusoidal** reference trajectories under **Unloaded vs. Loaded (**$200\text{ g}$**)** conditions—alongside automated parameter sweeps for $K_p$, $K_i$, and $K_d$.

## Hardware Setup

| Component | Model / Specification | Role | 
| ----- | ----- | ----- | 
| **Microcontroller** | ESP32 (`esp32dev`) | $50\text{ Hz}$ discrete PID loop, quadrature decoding, serial telemetry | 
| **Actuator** | Waveshare DCGM-3865-12V-EN-240RPM | $12\text{ V}$ geared PMDC motor with built-in quadrature encoder | 
| **Motor Driver** | BTS7960 High-Current H-Bridge | Bidirectional PWM actuation (`RPWM` / `LPWM`) | 
| **Current Sensor** | ACS712 ($185\text{ mV/A}$) | Armature current monitoring & supervisory stall/overcurrent protection | 
| **Power Supply** | Programmable DC Supply ($12\text{ V}$) | Regulated motor bus power | 
| **Loading Rig** | Cable & Pulley + Calibration Masses | Applies gravitational load disturbance ($\tau = m g r$, $200\text{ g}$ loaded tests) | 

## Control Architecture & Firmware

The ESP32 firmware (`src/main.cpp`, `src/hardware.cpp`, `include/config.h`) executes a discrete-time PID position controller at $50\text{ Hz}$ **(**$\Delta t = 20\text{ ms}$**)**:

$$
u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}
$$

where $e(t) = \theta_{\text{des}}(t) - \theta_{\text{act}}(t)$ is the angular position error in degrees.

### Key Firmware Features

* **Integral Anti-Windup & PWM Saturation:** Clamps the accumulated integral term ($e_{\text{int}}$) and bounds the H-bridge output to $[-255, 255]$.

* **Supervisory Stall Protection:** Continuously samples the ACS712 via windowed averaging and an Exponential Moving Average (EMA) low-pass filter, halting the motor if $\vert{}I_f\vert{} \ge I_{\max}$.

* **Reference Trajectories:**

  * **Step Input:** Constant target angle ($\theta_{\text{des}} = 180^\circ$ in `run_1`, $\theta_{\text{des}} = 360^\circ$ in `run_2` and `loaded_run`).

  * **Sinusoidal Input:** Smooth cosine-shifted wave starting at $0^\circ$ with zero initial velocity to prevent startup jerks and maintain cable tension:
    

    $$\theta_{\text{des}}(t) = \frac{A}{2}\bigl(1 - \cos(2\pi f t)\bigr), \quad A = 180^\circ,\; f = 0.5\text{ Hz}$$

* **Interactive Serial Command Interface (**$115200\text{ baud}$**):**

  * `s` — Execute step response test

  * `w` — Execute sinusoidal tracking test ($8\text{ s}$, 4 full cycles)

  * `r` — Return motor smoothly to home ($0^\circ$)

  * `z` — Zero encoder count at current position

  * `x` — Emergency stop

  * `g,Kp,Ki,Kd` — Live-update PID gains without reflashing

## Repository Structure

```
Unloaded_PID_Tracking/
├── platformio.ini                   # PlatformIO environment configuration (esp32dev)
├── include/
│   ├── config.h                     # Pin definitions, PID limits, and test durations
│   └── hardware.h                   # Hardware abstraction layer declarations
├── src/
│   ├── main.cpp                     # 50 Hz PID loop, trajectory generator, and serial CLI
│   └── hardware.cpp                 # BTS7960 PWM, encoder ISR, and ACS712 EMA filtering
├── scripts/
│   └── evaluate_pid.py              # Automated serial logger, python-control metrics, and plotting
└── data/
    ├── run_1/                       # Unloaded 180 deg step & 0.5 Hz sine (P, PD, PID)
    ├── run_2/                       # Unloaded 360 deg step & 0.5 Hz sine (P, PD, PID + metrics)
    ├── loaded_run/                  # Loaded (200 g) 360 deg step & 0.5 Hz sine (P, PD, PID + metrics)
    ├── run_3_0712/                  # Focused Ki variation step tests (ki_vals.txt, CSVs, plot)
    └── Sweeping_parameters/         # Systematic Kp, Ki, Kd sweeps (loaded & unloaded)
        ├── sweep_*_metrics.csv      # Aggregated step metrics across gain sweeps
        ├── sweep_*_step_responses.csv
        └── results/                 # Comparison bar charts, metric tables, and step overlays
```

## Usage Workflow

### 1. Build & Flash Firmware

Open the project in **VS Code with PlatformIO**, connect the ESP32, and upload:

```bash
pio run -t upload
```

*(Ensure the PlatformIO Serial Monitor is closed before running the Python script so the COM port is not locked.)*

### 2. Run Automated Evaluation

Install the Python dependencies (`pyserial`, `numpy`, `pandas`, `matplotlib`, `control`) and launch the evaluation menu:

```bash
python scripts/evaluate_pid.py
```

The script connects to the ESP32, allows live gain updates (`[7]`), encoder zeroing (`[6]`), returning to home (`[5]`), running unloaded/loaded step and sinusoidal tests (`[1]`–`[4]`), and automatically exports CSV logs, `python-control` step metrics, sinusoidal tracking errors, and 300-DPI plots (`[8]`).

## Experimental Results

### Controller Gains Tested (Baseline Comparison)

* **P Controller:** $K_p = 3.0,\; K_i = 0.0,\; K_d = 0.0$

* **PD Controller:** $K_p = 3.0,\; K_i = 0.0,\; K_d = 0.05$

* **PID Controller:** $K_p = 3.0,\; K_i = 0.03,\; K_d = 0.05$

### 1. Step Input Tracking ($360^\circ$ — `data/run_2/` vs. `data/loaded_run/`)

Step metrics are computed using `control.step_info()` with a $2\%$ settling-time threshold, and steady-state error ($e_{ss}$) is averaged over the final $0.5\text{ s}$ of the run.

| Condition | Controller | Rise Time $t_r$ (s) | Settling Time $t_s$ (s) | Overshoot (%) | Steady-State Error $e_{ss}$ (deg) | 
| ----- | ----- | ----- | ----- | ----- | ----- | 
| **Unloaded** | **P** | 0.22 | 0.52 | 8.43% | 2.64 | 
| **Unloaded** | **PD** | 0.24 | 0.50 | 3.66% | 1.98 | 
| **Unloaded** | **PID** | 0.24 | 0.52 | 4.03% | 2.64 | 
| **Loaded (**$200\text{ g}$**)** | **P** | 0.24 | 0.54 | 7.51% | 5.27 | 
| **Loaded (**$200\text{ g}$**)** | **PD** | 0.24 | 0.50 | 3.11% | 0.00 | 
| **Loaded (**$200\text{ g}$**)** | **PID** | 0.24 | 0.48 | 3.30% | 0.66 | 

*(Note: Initial unloaded* $180^\circ$ *step benchmarks in `data/run_1/` showed the same trend, with derivative action cutting overshoot from* $15.75\%$ *for P down to* $6.59\%$ *for PD and* $6.23\%$ *for PID at* $t_r \approx 0.14\text{ s}$*.)*

### 2. Sinusoidal Input Tracking ($180^\circ$ Peak-to-Peak, $0.5\text{ Hz}$)

Sinusoidal tracking metrics are computed across steady-state cycles 2–4 ($t \ge 2.0\text{ s}$), discarding the first cycle's startup transient.

| Condition | Controller | RMSE (deg) | Normalized RMSE (%) | MAE (deg) | Peak Error (deg) | 
| ----- | ----- | ----- | ----- | ----- | ----- | 
| **Unloaded** | **P** | 15.065 | 8.369% | 13.587 | 21.05 | 
| **Unloaded** | **PD** | 14.903 | 8.279% | 13.485 | 20.84 | 
| **Unloaded** | **PID** | 14.707 | 8.171% | 13.287 | 20.77 | 
| **Loaded (**$200\text{ g}$**)** | **P** | 14.801 | 8.223% | 13.285 | 22.46 | 
| **Loaded (**$200\text{ g}$**)** | **PD** | 14.914 | 8.286% | 13.417 | 23.12 | 
| **Loaded (**$200\text{ g}$**)** | **PID** | 14.566 | 8.092% | 13.079 | 22.46 | 

---

### 3. Parameter Sweeps (`data/Sweeping_parameters/` & `data/run_3_0712/`)

To evaluate sensitivity and identify optimal operating gains beyond the baseline set, systematic single-parameter sweeps were logged (`sweep_*_metrics.csv`, `sweep_*_step_responses.csv`) and visualized below.

#### A. Proportional Gain ($K_p$) Sweep — Loaded

![Kp Loaded Step Responses](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kp_loaded_step_response_all.png)

![Kp Loaded Metrics Bars](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kp_loaded_metrics_bars.png)

<!-- ![Kp Loaded Metrics Table](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kp_loaded_metrics_table.png) -->

#### B. Integral Gain ($K_i$) Sweep — Unloaded

![Ki Unloaded Step Responses](Unloaded_PID_Tracking/data/Sweeping_parameters/results/ki_sweep_step_response_all.png)

![Ki Unloaded Metrics Bars](Unloaded_PID_Tracking/data/Sweeping_parameters/results/ki_sweep_metrics_bars.png)

<!-- ![Ki Unloaded Metrics Table](Unloaded_PID_Tracking/data/Sweeping_parameters/results/ki_sweep_metrics_table.png) -->

<!-- *Focused $K_i$ Step Tracking Comparison (`Unloaded_PID_Tracking/data/run_3_0712/`):*

![Ki Focused Step Comparison](Unloaded_PID_Tracking/data/run_3_0712/step_tracking_comparison.png) -->

#### C. Integral Gain ($K_i$) Sweep — Loaded

![Ki Loaded Step Responses](Unloaded_PID_Tracking/data/Sweeping_parameters/results/ki_loaded_step_response_all.png)

![Ki Loaded Metrics Bars](Unloaded_PID_Tracking/data/Sweeping_parameters/results/ki_loaded_metrics_bars.png)

<!-- ![Ki Loaded Metrics Table](Unloaded_PID_Tracking/data/Sweeping_parameters/results/ki_loaded_metrics_table.png) -->

#### D. Derivative Gain ($K_d$) Sweep — Unloaded (Run 1)

![Kd Sweep Step Responses](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kd_step_response_all.png)

![Kd Sweep Metrics Bars](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kd_metrics_bars.png)

<!-- ![Kd Sweep Metrics Table](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kd_metrics_table.png) -->

#### E. Derivative Gain ($K_d$) Sweep — Unloaded (Run 2)

![Kd Sweep 2 Step Responses](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kd2_step_response_all.png)

![Kd Sweep 2 Metrics Bars](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kd2_metrics_bars.png)

<!-- ![Kd Sweep 2 Metrics Table](Unloaded_PID_Tracking/data/Sweeping_parameters/results/kd2_metrics_table.png) -->

---

## Key Takeaways

1. **Effective Derivative Damping:** Introducing $K_d = 0.05$ consistently reduces step overshoot by more than half across both unloaded and loaded conditions without sacrificing rise time.

2. **Load Disturbance Rejection:** Under a $200\text{ g}$ hanging load, pure proportional control exhibits a $5.27^\circ$ steady-state droop, whereas PD and PID maintain sub-degree steady-state accuracy ($0.00^\circ$–$0.66^\circ$) and faster settling ($0.48\text{ s}$ for PID).

3. **Sinusoidal Phase Lag:** Sinusoidal tracking error ($\sim 8.1\%$–$8.4\%$ NRMSE) is primarily governed by a $\sim 40\text{ ms}$ phase lag at $0.5\text{ Hz}$ due to the following error required by $K_p = 3.0$ to sustain peak velocity ($\approx 283^\circ/\text{s}$), with the PID controller achieving the lowest RMSE in both unloaded ($14.71^\circ$) and loaded ($14.57^\circ$) runs.

4. **Static Friction Deadband:** Small residual steady-state errors ($1.98^\circ$–$2.64^\circ$ unloaded) occur when the proportional control effort drops below the gearbox's static-friction deadband.

## Contributors

* **Ayush Kumar**

* **Maitreyee**