# 7Semi MLX90393 Calibration & Teleoperation (`7Semi_calibration`)

PlatformIO (`esp32dev`, Arduino framework) firmware and Python host tools for calibrating a **7Semi MLX90393** 3D Hall-effect sensor to measure linear displacement of a tendon-driven **whiffletree / compliant mechanism**, using a Waveshare DC gearmotor with a **BTS7960** driver, **4× quadrature encoder**, **ACS712** overcurrent protection, and a **100 Hz** on-board PID position controller.

---

## Hardware & ESP32 Pinout

| Subsystem | Signal | ESP32 GPIO | Notes |
| :--- | :--- | :---: | :--- |
| **BTS7960 Motor Driver** | `RPWM` / `LPWM` | `25` / `26` | `INVERT_MOTOR_DIRECTION = true` |
| **BTS7960 Enable** | `R_EN` / `L_EN` | `18` / `19` | `LOW` = coast (freewheel), `HIGH` = active |
| **Quadrature Encoder** | `ENC_A` / `ENC_B` | `32` / `33` | 4× Gray-code ISR (`CHANGE` on A & B), `2184 counts/rev` ($\approx 0.013\text{ mm/count}$) |
| **ACS712 5A Current** | `CURRENT_SENSE` | `34` (ADC1) | `0.185 V/A`, startup zero-cal, `3.0 A` stall cutoff |
| **7Semi MLX90393** | `SDA` / `SCL` | `23` / `22` | I2C address `0x0C` @ `100 kHz`, `3.3 V` logic |

- **Pulley Kinematics:** Effective pitch diameter `DEFAULT_PULLEY_DIAM_MM = 9.2 mm` (adjustable live via `d,<mm>`), circumference $\approx 28.90\text{ mm/rev}$.
- **PID Controller:** `100 Hz` (`10 ms` loop), default gains `Kp = 3.0`, `Ki = 0.03`, `Kd = 0.05` (tunable live via `g,Kp,Ki,Kd`).

---

## Project Structure

```text
seven_semi_calibration/
├── platformio.ini            # ESP32 Dev Module config & Adafruit MLX90393 dependency
├── include/
│   ├── config.h              # Pinout, encoder/pulley constants, PID & timing defaults
│   ├── hardware.h            # BTS7960, 4x encoder, ACS712 interface
│   └── hall_sensor.h         # MLX90393 reading & accumulator types
├── src/
│   ├── main.cpp              # 100 Hz PID state machine, sweep/recording & teleop CLI
│   ├── hardware.cpp          # BTS7960 PWM/coast, 4x quadrature ISR, ACS712 EMA
│   └── hall_sensor.cpp       # Adafruit MLX90393 driver (1x / 5x gain, OSR1/FILTER2)
├── scripts/
│   ├── log_and_fit.py        # Calibration sweep logger, FWD/REV curve fitter & hysteresis plot
│   ├── monitor_7semi.py      # Live 3-axis (Bx/By/Bz) time-series monitor + EMA & move sampling
│   └── teleop_motor.py       # Real-time W/S keyboard teleop & Encoder vs. 7Semi travel HUD/plot
└── calibration_data/         # Recorded CSV logs and generated plots
```

---

## Setup & Installation

### 1. Build & Flash Firmware (PlatformIO)
```powershell
pio run --target upload
```

### 2. Python Host Dependencies
```powershell
pip install pyserial numpy matplotlib scipy
```

---

## Usage

### 1. Calibration Sweep, Separate FWD/REV Fits & Hysteresis (`scripts/log_and_fit.py`)
```powershell
python scripts/log_and_fit.py --port COM3
```
**Typical workflow in the terminal:**
1. `t` — Enter manual taut-finder mode (motor coasts freely; streams live `deg`, `counts`, `mm`, and `|B|`). Rotate the shaft by hand until the tendon is just taut.
2. `zh` — Zero the encoder at the taut position and actively hold `0.00 mm` with PID (or `z` to zero and stay idle).
3. `dur,2` — *(Optional)* Set raw 100 Hz recording duration per sweep point in seconds (default `1.0 s`).
4. `s,1,1` — Run an automated forward + reverse sweep (`0 → 20 → 0 mm` in `1 mm` steps, 1 cycle), **or** `p,5` for a paused sweep where you measure with calipers, remove metallic calipers from the magnet, and send `n,<caliper_mm>[,sec]`.
5. Press `Ctrl+C` when finished to save the raw CSV, generate the 3-panel plot (**FWD vs. REV output curves**, **separate FWD & REV inverse fits**, and **point-by-point FWD − REV hysteresis curve**), and print ready-to-paste C++ calibration functions.

**Re-plot an existing CSV offline:**
```powershell
python scripts/log_and_fit.py --fit calibration_data/<file>.csv
```

---

### 2. Live 3-Axis Time-Series & Sample-While-Moving Monitor (`scripts/monitor_7semi.py`)
Plots raw and EMA-filtered (`alpha = 0.15`) `Bx`, `By`, `Bz` in 3 separate subplots:
```powershell
# Static timed recordings at different positions (e.g. m,10,15 or rec,10)
python scripts/monitor_7semi.py --port COM3 --duration 10

# Sample while moving to a target (e.g. type 'm, 20, 0.01' to sample every 0.01 s during motion)
python scripts/monitor_7semi.py --port COM3 --sample-while-moving
```

---

### 3. Real-Time Keyboard Teleoperation & Live Travel Validation (`scripts/teleop_motor.py`)
```powershell
python scripts/teleop_motor.py --port COM3
```
- **Controls:** Hold **`W`** (CW) / **`S`** (ACW), release to actively PID-hold, **`E`/`D`** (fine step), **`[`/`]`** (speed), **`Z`** (zero), **`C`** (coast/hold toggle), **`0`/`H`** (home), **`X`** (E-stop), **`Q`** (safe quit + save CSV & plot).
- **Replay a recorded session offline:**
  ```powershell
  python scripts/teleop_motor.py --replay calibration_data/teleop_<timestamp>.csv
  ```

---

## Calibrated Displacement Model (`By` Channel)

`scripts/teleop_motor.py` estimates linear displacement from `By` using an inverse dipole model with a direction-aware backlash ("play") operator and velocity-adaptive EMA (`alpha = 0.2 → 0.85`):

$$B_y(x) = -\frac{A}{\left[1 + \left(\frac{x - x_1}{w}\right)^2\right]^m} \quad \Longleftrightarrow \quad x = x_{1,\text{eff}} + w\sqrt{\left(\frac{A}{|B_y|}\right)^{1/m} - 1}$$

Current fitted parameters (`teleop_20261208_155648.csv`, taut `0–24 mm` range):
- `A_mT = 9.500598`, `w_mm = 12.844512`, `m = 2.426287`
- `x1_fwd_mm = -1.203166`, `x1_rev_mm = -1.796461` (`0.593 mm` backlash play band)
- **Taut-range accuracy:** `RMSE = 0.145 mm`, `MAE = 0.086 mm`

---

## Firmware Serial CLI Quick Reference (`115200 baud`)

| Command | Description |
| :--- | :--- |
| `t` | Manual taut-finder mode (motor coasts, streams live angle/counts/mm/Hall at 5 Hz) |
| `z` / `zh` | Zero encoder at current position (`z` = idle, `zh` = actively hold `0 mm`) |
| `r` | Print immediate 16× averaged Hall & encoder snapshot |
| `m,<mm>[,sec]` | Move to `<mm>`, record raw 100 Hz Hall data for `[sec]` s, and hold |
| `mv,<mm>[,dt]` | Move to `<mm>` while sampling Hall every `[dt]` s (default `0.01 s`), then hold |
| `rec,<sec>` | Record raw 100 Hz Hall data for `<sec>` s at current position |
| `dur,<sec>` | Set default recording duration per sweep point |
| `s[,step[,cyc]]` | Automated forward + reverse sweep (`0 → max → 0 mm`) |
| `p[,step[,cyc]]` | Paused caliper-verified sweep (`n[,mm[,sec]]` to record & advance) |
| `d,<mm>` / `max,<mm>` / `dir,<-1\|1>` | Live-update pulley diameter, max sweep travel, or pull sign |
| `range,<5\|25>` | Switch MLX90393 gain (`25` = 1× wide range, `5` = 5× high sensitivity) |
| `g,<Kp>,<Ki>,<Kd>` | Live-update PID gains |
| `h` / `x` | Gentle return to `0 mm` home / Emergency stop (`PWM = 0`) |
