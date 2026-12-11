# ESP32 FX293X Compression Load Cell Dynamometer

A compact force and mass measurement unit built with an **ESP32** and a **TE Connectivity FX293X** amplified analog compression load cell ($0.5\text{ V}$ to $4.5\text{ V}$ output). This repository documents the hardware interface, signal conditioning, and both the legacy (MATLAB linear regression) and current (on-board 5-point consecutive difference) calibration and testing workflows.

---

## 1. Hardware Overview & Wiring

### Components
* **Microcontroller:** ESP32 Development Board ($3.3\text{ V}$ logic/ADC, $5\text{ V}$ USB supply rail)
* **Load Cell:** TE Connectivity **FX293X** Compact Compression Load Cell (Amplified $0.5\text{ V}$ to $4.5\text{ V}$ analog output)
* **Voltage Divider Resistors:** $3 \times 12\text{ k}\Omega$ resistors ($R_1 = 12\text{ k}\Omega$, $R_2 = 12\text{ k}\Omega + 12\text{ k}\Omega = 24\text{ k}\Omega$)
* **Optional Noise Filter:** $100\text{ nF}$ ($0.1\ \mu\text{F}$) ceramic capacitor across $R_2$ (GPIO 34 to GND)

### Why a Voltage Divider Is Required
The FX293X requires a **$5\text{ V}$** excitation supply (available from the ESP32 board's `5V`/`VIN` pin) and outputs up to **$4.5\text{ V}$** at full rated load. However, ESP32 ADC pins are strictly **$3.3\text{ V}$ max**. The resistor divider scales the sensor output by a factor of $\frac{2}{3}$:

$$K_{\text{div}} = \frac{R_2}{R_1 + R_2} = \frac{24\text{ k}\Omega}{12\text{ k}\Omega + 24\text{ k}\Omega} \approx 0.6667$$

* **Zero Load ($0.5\text{ V}$):** Scaled to **$0.333\text{ V}$** at GPIO 34
* **Full-Scale Load ($4.5\text{ V}$):** Scaled to **$3.000\text{ V}$** at GPIO 34 (safely below $3.3\text{ V}$)

### Circuit Schematic

```text
FX29 Pin 3 (Yellow / 0+ Output)
              |
         [ R1: 12 kOhm ]
              |
              +---------> ESP32 ADC Pin (GPIO 34) [Brown wire]
              |
         [ R2a: 12 kOhm ]
              |  (Shared breadboard row)
         [ R2b: 12 kOhm ]
              |
              v
        Common GND Rail [Black jumper to ESP32 GND]
```

### Pinout Summary

| From | Wire / Pin | To | Notes |
| :--- | :--- | :--- | :--- |
| **FX29 Pin 4** | Red ($V+$) | **ESP32 `5V` / `VIN`** | $5\text{ V}$ sensor supply |
| **FX29 Pin 1** | Black (Common) | **ESP32 `GND`** | Shared ground reference |
| **FX29 Pin 2** | White (N/A) | *Unconnected* | Unused on analog FX293X |
| **FX29 Pin 3** | Yellow (`0+`) | **Top of $R_1$ ($12\text{ k}\Omega$)** | $0.5\text{ V}$ to $4.5\text{ V}$ analog signal |
| **Middle Junction** | Brown jumper | **ESP32 `GPIO 34`** | Scaled $0.333\text{ V}$ to $3.000\text{ V}$ input |
| **Bottom of $R_{2b}$** | Black jumper | **ESP32 `GND`** | Completes $24\text{ k}\Omega$ lower leg |

### Mechanical Mounting Notes
* Support the load cell flat on its outer bottom perimeter on a rigid surface.
* Apply compressive loads strictly to the **spherical center boss** using a flat, centered loading platform to avoid off-axis loading.

---

## 2. Calibration Method 1 (Legacy): 10-Point MATLAB Linear Regression

### Procedure
1. **Data Capture:** An ESP32 capture sketch averaged $100$ ADC readings (`analogReadMilliVolts`) on Serial command (`r`) and restored the pre-divider sensor voltage ($V_{\text{sensor}} = V_{\text{pin}} / K_{\text{div}}$).
2. **Weight Sweep:** Standardized $50\text{ g}$ weights were stacked from **$0\text{ g}$ to $450\text{ g}$** in $50\text{ g}$ increments ($10$ data points total).
3. **Curve Fitting:** The recorded `(mass, voltage)` pairs were fitted in MATLAB (`fx293_parameter_calibration.m`) using first-order linear regression (`polyfit(mass, voltage, 1)`):

$$V_{\text{sensor}}(m) = S \cdot m + V_0$$

### Legacy Calibration Results
* **Fitted Equation:** $V = 0.3651 \cdot m + 574.80$
* **Sensitivity ($S$):** `0.3651 mV/g`
* **Zero Baseline ($V_0$):** `574.80 mV`
* **Goodness of Fit ($R^2$):** `0.9968`

![FX293X Load Cell Calibration Curve](FX293X%20Calibration%20Curve.png)

### Limitations Identified During Testing
When the legacy parameters were tested in live measurement mode, the calculated mass fluctuated noticeably due to:
* **No startup tare:** Using a hardcoded $574.80\text{ mV}$ baseline did not compensate for small USB $5\text{ V}$ rail shifts (the FX293X is ratiometric).
* **Short sampling window:** Averaging $64$ samples over $\approx 16\text{ ms}$ did not reject $50\text{ Hz}$ AC mains hum ($20\text{ ms}$ period).
* **No temporal smoothing:** Raw loop-to-loop ADC jitter ($\approx 0.8\text{ mV}$ per 12-bit step, equivalent to $> 2\text{ g}$) passed directly to the output.
* **Low-load seating nonlinearity:** Including $0\text{ g}$ in the fit introduced slight seating variance before the spherical center boss was preloaded.

---

## 3. Calibration Method 2 (Current): 5-Point Consecutive Difference Method

### Procedure
A dedicated calibration-only ESP32 sketch (`fx293_calibration.ino`) performs the entire calibration on-board via the Serial Monitor (`115200` baud, line ending set to `Newline`):

1. **Mains-Rejecting Sampling:** Each reading averages **$80$ samples spaced at $250\ \mu\text{s}$** (an exact **$20\text{ ms}$** window to reject $50\text{ Hz}$ mains noise). Each calibration point averages **$30$ of these windows** ($0.6\text{ s}$ total).
2. **Preloaded 5-Point Capture:** Weights are applied from **$50\text{ g}$ to $250\text{ g}$ in $50\text{ g}$ steps** ($50, 100, 150, 200, 250\text{ g}$). Starting at $50\text{ g}$ preloads the center boss cleanly.
3. **Consecutive Differences:** The sketch computes the $4$ step differences ($d_1 = V_{100} - V_{50}$, $\dots$, $d_4 = V_{250} - V_{200}$) and prints each one so outliers can be spotted immediately.
4. **Parameter Extraction:**
   * **Calibration Factor ($\text{mV}$ per $50\text{ g}$):** Average of $d_1 \dots d_4$
   * **Sensitivity ($\text{mV/g}$):** $\text{Calibration Factor} / 50.0$
   * **Extrapolated Zero Baseline ($V_{0\text{g}}$):** $V_{50\text{g}} - \text{Calibration Factor}$

### Current Calibration Results
```cpp
const float ZERO_BASELINE_MV      = 578.68f;
const float CAL_FACTOR_MV_PER_50G = 16.764f;
const float SENSITIVITY_MV_PER_G  = 0.3353f;
```

---

## 4. Testing & Live Measurement Workflow

To keep firmware modular (Arduino compiles all `.ino` files in a single folder together), calibration and testing are kept in **separate sketch folders**:

```text
dynamometer_fx293x/
├── README.md
├── FX293X Calibration Curve.png
├── fx293_parameter_calibration.m   # Legacy MATLAB regression script
├── fx293_calibration/
│   └── fx293_calibration.ino       # Current 5-point calibration utility (50-250 g)
└── fx293_test/
    └── fx293_test.ino              # Live dynamometer & parameter verification sketch
```

### Signal Processing in `fx293_test.ino`
* **$20\text{ ms}$ Windowed ADC Read:** Matches the calibration sketch exactly ($80$ samples at $250\ \mu\text{s}$).
* **EMA Low-Pass Filter:** Smooths loop-to-loop jitter (`EMA_ALPHA = 0.20f`).
* **Zero Deadband:** Suppresses idle noise below $1.5\text{ g}$ to $0.0\text{ g}$.
* **Force Conversion:**
  $$\text{Mass (g)} = \frac{V_{\text{filtered}} - V_{\text{zero}}}{\text{CAL\_FACTOR\_MV\_PER\_50G}} \times 50.0$$
  $$\text{Force (N)} = \frac{\text{Mass (g)}}{1000.0} \times 9.80665$$

### Serial Monitor Verification Commands (`115200` baud)
* **`t`** — **Tare:** Captures a $0.6\text{ s}$ unloaded average and sets it as the active zero baseline.
* **`r`** — **Reset Zero:** Reverts the active zero baseline back to the calibrated `ZERO_BASELINE_MV` ($578.68\text{ mV}$).
* **`s`** — **Snapshot:** Captures a $0.6\text{ s}$ averaged reading of a static weight (bypassing EMA lag) to verify accuracy against standardized weights.