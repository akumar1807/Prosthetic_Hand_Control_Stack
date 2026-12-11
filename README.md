# PMDC Motor Characterization Toolbox (`pmdc_toolbox`)

## Overview & Purpose
To safely and effectively control the two-finger underactuated prosthetic hand, it is critical to understand the hardware limits, load capacities, and stress conditions of the actuators driving the compliant mechanism. Furthermore, establishing an accurate empirical motor model is essential for designing advanced, dynamics-based control algorithms.

This toolbox provides the embedded firmware (ESP32/Arduino), data logging utilities, and MATLAB analysis scripts required to experimentally determine the key electromechanical characteristics of Permanent Magnet DC (PMDC) motors:
* **No-Load Speed ($\omega_0$):** Rotational speed of the motor at rated voltage under zero external load.
* **No-Load Current ($I_0$):** Baseline steady-state current drawn by the motor under no load.
* **Speed–Current Relationship ($\omega$ vs. $I$):** How angular velocity degrades as current draw (and load) increases.
* **Torque–Current Relationship ($\tau$ vs. $I$):** The electromechanical coupling between supply current and output shaft torque.
* **Stall Current ($I_{\text{stall}}$) & Stall Torque ($\tau_{\text{stall}}$):** Maximum current drawn and torque produced when the output shaft is constrained at zero rotational speed.
* **Motor Response Time:** Transient time required for the motor to respond with movement following a step stimulus.

---

## Hardware Setup

### Motors Tested
1. **Solid Shaft JGY370 DC12V Worm Reduction Motor**
   * **Rated Voltage:** 12 V DC
   * **Max Current:** ~2 A under maximum shaft load
   * **Feedback:** External AS5600 magnetic encoder with a diametrically polarized magnet mounted on the shaft.
2. **Waveshare DCGM-3865-12V-EN-240RPM**
   * **Rated Voltage:** 12 V DC
   * **Theoretical Max Speed:** 240 RPM
   * **Feedback:** In-built quadrature encoder for angular position measurement.

### Electronics & Instrumentation
* **Microcontroller:** ESP32
* **Motor Driver:** BTS7960 High-Current DC Motor H-Bridge Driver
* **Position Sensor (for JGY370):** AS5600 Magnetic Encoder
* **Power & Current Measurement:** Wanptek Programmable DC Power Supply (used for constant voltage supply and steady-state current readout)

---

## Methodology & Principles

### 1. No-Load Speed and Current
* Angular position ($\theta$) is read either from the AS5600 magnetic encoder (for the JGY370 motor) or from the built-in encoder (for the Waveshare motor).
* By sampling the angular position at a fixed rate, the discrete-time angular velocity ($\omega_k$) is computed as:
  $$\omega_k = \frac{\theta_k - \theta_{k-1}}{t_k - t_{k-1}}$$
* The steady-state no-load current is read directly from the programmable DC power supply once the motor reaches steady state.

### 2. Speed–Current and Torque–Current Relationships
* The motor is driven at a fixed PWM value under a constant DC supply voltage.
* Known calibration weights ($m$) ranging from **50 g to 450 g** (in steps of 50 g) are attached to the motor shaft via a pulley of known radius ($r$) and cable mechanism.
* The resistive load torque ($\tau$) applied to the shaft is calculated via:
  $$\tau = m \cdot g \cdot r$$
* For each load increment, the steady-state angular speed ($\omega$) and supply current ($I$) are recorded. The average angular speed and torque are calculated for each load and plotted against their respective current values using a MATLAB script (`current_speed_torque_relationship.m`).

### 3. Stall Current and Torque
* **Stall Current:** Measured directly from the DC power supply by mechanically constraining the motor shaft at a small voltage for 1–2 seconds.
* **Stall Torque:** Measured using a load cell while the shaft is constrained.

---

## Repository Structure

* `ang_pos_measurement.ino` – Firmware to read raw angular position from encoders
* `ang_vel_measurement.ino` – Firmware for real-time angular velocity calculation
* `torque_current_speed_relationship.ino` – Firmware for running fixed-PWM load tests
* `pid_pmdc_control.ino` – Closed-loop PID control implementation for the PMDC motor
* `config.h` / `new_config.h` – Configuration headers for hardware pins and parameters
* `motor_characterization_data.csv` – Logged experimental dataset
* `current_speed_torque_relationship.m` – MATLAB script to process data and generate characteristic plots
* `motor_characteristics_plot.jpg` – Generated Speed–Current and Torque–Current characteristic curves
* `torque_back_emf_estimation.m` – MATLAB script for linear regression to estimate $K_t$, $K_b$, and $I_0$
* `new_motor_constant_fit.jpg` – Linear regression plots for Torque vs. Current ($\tau$–$I$) and Speed vs. Current ($\omega$–$I$)
* `README.md` – Project documentation

---

## Experimental Results

### Waveshare DCGM-3865-12V-EN-240RPM

#### 1. Experimental Test Parameters
* **DC Supply Voltage:** 12 V
* **PWM Value:** 50 (on an 8-bit scale of 0 to 255)
* **Power Supply Current Limit:** 3 A
* **Applied Loads:** ~0 g to 450 g (in steps of 50 g)

#### 2. Measured Motor Parameters

| Parameter | Measured Value |
| :--- | :--- |
| **No-Load Speed ($\omega_0$)** | 51.2483 RPM (~5.37 rad/s) |
| **No-Load Current ($I_0$)** | 0.027 A |
| **Stall Current ($I_{\text{stall}}$)** | *TBD* |
| **Stall Torque ($\tau_{\text{stall}}$)** | *TBD* |
| **Motor Response Time** | *TBD* |

#### 3. Speed–Current ($\omega$ vs. $I$) and Torque–Current ($\tau$ vs. $I$) Data
From the experimental characterization plots across the 10 load steps (0 g to 450 g in 50 g increments), the steady-state data points are observed as follows:

| Load Step (g) | Supply Current $I$ (A) | Angular Velocity $\omega$ (rad/s) | Load Torque $\tau$ (N·m) |
| :---: | :---: | :---: | :---: |
| **0 (No Load)** | 0.027 | 5.37 | 0.000 |
| **50** | 0.031 | 5.16 | 0.015 |
| **100** | 0.034 | 4.99 | 0.029 |
| **150** | 0.038 | 4.78 | 0.044 |
| **200** | 0.042 | 4.58 | 0.059 |
| **250** | 0.047 | 4.38 | 0.074 |
| **300** | 0.051 | 4.19 | 0.088 |
| **350** | 0.055 | 3.94 | 0.103 |
| **400** | 0.059 | 3.74 | 0.118 |
| **450** | 0.063 | 3.52 | 0.132 |

#### 4. Key Observations from Characteristic Curves
* **Speed–Current Relationship ($\omega$ vs. $I$):** As mechanical loading increases from 0 g to 450 g, the supply current increases from **0.027 A to 0.063 A**, while the angular velocity decreases almost linearly from **5.37 rad/s to 3.52 rad/s**.
* **Torque–Current Relationship ($\tau$ vs. $I$):** Output load torque scales almost linearly with supply current draw, rising from **0 N·m at 0.027 A** (no-load current $I_0$) up to **0.132 N·m at 0.063 A**.

![Motor Characteristics Plot](motor_characteristics_plot.jpg)

#### 5. Estimated Motor Constants ($K_t$ and $K_b$)
Using linear regression on the empirical data via $\tau = K_t(I - I_0)$ and $K_b\ [\text{V/(rad/s)}] = K_t\ [\text{N}\cdot\text{m/A}]$ (computed in `torque_back_emf_estimation.m` at ~20% duty cycle, PWM = 50):

* **Torque vs. Current ($\tau$–$I$) Linear Fit:** $\tau = 3.5864 \cdot I - 0.0938$ ($\text{MSE} = 1.80 \times 10^{-6}$)
* **Speed vs. Current ($\omega$–$I$) Linear Fit:** $\omega = -50.36 \cdot I + 6.72$ ($\text{MSE} = 4.62 \times 10^{-4}$)

| Parameter | Value |
| :--- | :--- |
| **No-Load Speed ($\omega_0$)** | 51.25 RPM (5.37 rad/s) |
| **Extrapolated No-Load Current ($I_0$)** | 0.026 A |
| **Torque Constant ($K_t$)** | 3.5864 N·m/A |
| **Back-EMF Constant ($K_b$)** | 0.3756 V/RPM (3.5864 V/(rad/s)) |

![Estimated Motor Constants and Linear Fit](new_motor_constant_fit.jpg)

---

## Contributors
* **Ayush Kumar**
* **Maitreyee Gedam**