#include <Arduino.h>

// =======================================================
// 1. HARDWARE DEFINITIONS & RESISTOR DIVIDER RATIO
// =======================================================
const int LOADCELL_ADC_PIN = 34;

// Must match the calibration sketch exactly (R1 = 12k, R2 = 12k + 12k = 24k)
const float R1 = 12000.0f;
const float R2 = 24000.0f;
const float DIVIDER_SCALE = R2 / (R1 + R2);

// =======================================================
// 2. PASTE YOUR CALIBRATION PARAMETERS HERE
// =======================================================
const float ZERO_BASELINE_MV       = 578.68f; // Extrapolated 0 g (V_50g - CalFactor)
const float CAL_FACTOR_MV_PER_50G  = 16.764f;
const float SENSITIVITY_MV_PER_G   = 0.3353f;

const float MASS_STEP_G = 50.0f;

// =======================================================
// 3. FILTER & DISPLAY SETTINGS
// =======================================================
const float EMA_ALPHA      = 0.20f; // 0.10 = smoother/slower, 0.30 = faster
const float DEADBAND_GRAMS = 1.5f;  // Keeps tiny idle noise at 0.0 g

float activeZero_mV = ZERO_BASELINE_MV;
float filtered_mV   = 0.0f;
bool filterInitialized = false;

// =======================================================
// 4. SENSOR SAMPLING HELPERS
// =======================================================

// Averages 80 samples over 20 ms (matches calibration sketch & rejects 50 Hz noise)
float readSensorVoltage_mV() {
  const int NUM_SAMPLES = 80;
  double sum_pin_mV = 0.0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    sum_pin_mV += (double)analogReadMilliVolts(LOADCELL_ADC_PIN);
    delayMicroseconds(250);
  }

  float avgPin_mV = (float)(sum_pin_mV / (double)NUM_SAMPLES);
  return avgPin_mV / DIVIDER_SCALE;
}

// Takes a 0.6 s stable average (useful for taring or checking a single weight)
float readStableVoltage_mV() {
  const int READS = 30;
  double sum = 0.0;
  for (int i = 0; i < READS; i++) {
    sum += (double)readSensorVoltage_mV();
  }
  return (float)(sum / (double)READS);
}

void flushSerialInput() {
  while (Serial.available() > 0) {
    Serial.read();
  }
}

void tareDynamometer() {
  Serial.println("\n>>> Taring... Keep load cell unloaded.");
  delay(200);
  activeZero_mV = readStableVoltage_mV();
  filtered_mV = activeZero_mV;
  filterInitialized = true;
  Serial.printf(">>> New Live Zero Baseline = %.2f mV\n\n", activeZero_mV);
}

// =======================================================
// 5. SETUP & MAIN LOOP
// =======================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  analogReadResolution(12);
  analogSetPinAttenuation(LOADCELL_ADC_PIN, ADC_11db);

  Serial.println("\n=======================================================");
  Serial.println("  FX293X Calibration Verification / Live Test Sketch");
  Serial.println("=======================================================");
  Serial.printf("Loaded Zero Baseline : %.2f mV\n", ZERO_BASELINE_MV);
  Serial.printf("Loaded Cal Factor    : %.3f mV / 50 g (%.4f mV/g)\n",
                CAL_FACTOR_MV_PER_50G, SENSITIVITY_MV_PER_G);
  Serial.println("-------------------------------------------------------");
  Serial.println("Commands (Serial Monitor):");
  Serial.println("  't' -> Re-tare at current 0 g load");
  Serial.println("  'r' -> Reset zero back to calibrated ZERO_BASELINE_MV");
  Serial.println("  's' -> Take a 0.6 s averaged snapshot of current weight");
  Serial.println("-------------------------------------------------------");
  Serial.println("Raw_mV\t\tFilt_mV\t\tMass (g)\tForce (N)");
}

void loop() {
  // Handle Serial commands
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    flushSerialInput();

    if (cmd == 't' || cmd == 'T') {
      tareDynamometer();
    } else if (cmd == 'r' || cmd == 'R') {
      activeZero_mV = ZERO_BASELINE_MV;
      filterInitialized = false;
      Serial.printf("\n>>> Reset zero back to ZERO_BASELINE_MV (%.2f mV)\n\n", activeZero_mV);
    } else if (cmd == 's' || cmd == 'S') {
      float snap_mV = readStableVoltage_mV();
      float snap_mass_g = ((snap_mV - activeZero_mV) / CAL_FACTOR_MV_PER_50G) * MASS_STEP_G;
      float snap_force_N = (snap_mass_g / 1000.0f) * 9.80665f;
      Serial.printf("\n>>> SNAPSHOT (0.6 s avg): %.2f mV | Mass: %.2f g | Force: %.4f N\n\n",
                    snap_mV, snap_mass_g, snap_force_N);
    }
  }

  // 1. Acquire and smooth voltage
  float raw_mV = readSensorVoltage_mV();
  if (!filterInitialized) {
    filtered_mV = raw_mV;
    filterInitialized = true;
  } else {
    filtered_mV = (EMA_ALPHA * raw_mV) + ((1.0f - EMA_ALPHA) * filtered_mV);
  }

  // 2. Compute mass using CAL_FACTOR_MV_PER_50G
  float delta_mV = filtered_mV - activeZero_mV;
  float mass_grams = (delta_mV / CAL_FACTOR_MV_PER_50G) * MASS_STEP_G;

  if (fabs(mass_grams) < DEADBAND_GRAMS) {
    mass_grams = 0.0f;
  }

  float force_N = (mass_grams / 1000.0f) * 9.80665f;

  Serial.printf("%.2f mV\t%.2f mV\t%.1f g\t\t%.3f N\n",
                raw_mV, filtered_mV, mass_grams, force_N);

  delay(80);
}