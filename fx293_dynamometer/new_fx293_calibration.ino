#include <Arduino.h>

// =======================================================
// 1. HARDWARE DEFINITIONS & RESISTOR DIVIDER RATIO
// =======================================================
const int LOADCELL_ADC_PIN = 34;

// R1 = 12k, R2 = 12k + 12k = 24k -> Divider scale = 2/3
const float R1 = 12000.0f;
const float R2 = 24000.0f;
const float DIVIDER_SCALE = R2 / (R1 + R2);

// =======================================================
// 2. CALIBRATION CONFIGURATION (50 g to 250 g)
// =======================================================
const int NUM_CAL_POINTS = 5;
const float CAL_MASSES_G[NUM_CAL_POINTS] = {50.0f, 100.0f, 150.0f, 200.0f, 250.0f};
const float MASS_STEP_G = 50.0f;

// =======================================================
// 3. SENSOR SAMPLING HELPERS
// =======================================================

// Averages 80 samples over 20 ms (rejects 50 Hz mains noise)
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

// Takes a heavily averaged reading (0.6 s) for stable calibration points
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

void waitForUserConfirmation() {
  flushSerialInput();
  while (Serial.available() == 0) {
    delay(10);
  }
  delay(50);
  flushSerialInput();
}

// =======================================================
// 4. 5-POINT DIFFERENCE CALIBRATION ROUTINE
// =======================================================
void runFivePointCalibration() {
  float readings_mV[NUM_CAL_POINTS];

  Serial.println("\n==================================================");
  Serial.println("  FX293X 5-POINT CALIBRATION (50 - 250 g)");
  Serial.println("==================================================");
  Serial.println("Ensure Serial Monitor line ending is set to 'Newline'.");

  // Step 1: Capture the 5 readings (50, 100, 150, 200, 250 g)
  for (int i = 0; i < NUM_CAL_POINTS; i++) {
    Serial.printf("\n[%d/5] Place %.0f g on the load cell, then press ENTER...",
                  i + 1, CAL_MASSES_G[i]);
    waitForUserConfirmation();

    Serial.print(" Sampling...");
    readings_mV[i] = readStableVoltage_mV();
    Serial.printf(" Done! V(%.0f g) = %.2f mV\n", CAL_MASSES_G[i], readings_mV[i]);
  }

  // Step 2: Calculate differences between consecutive readings
  Serial.println("\n--- Consecutive Differences (per 50 g step) ---");
  float diffSum = 0.0f;
  for (int i = 0; i < NUM_CAL_POINTS - 1; i++) {
    float diff = readings_mV[i + 1] - readings_mV[i];
    diffSum += diff;
    Serial.printf("  d%d (%.0f g - %.0f g) = %.2f mV\n",
                  i + 1, CAL_MASSES_G[i + 1], CAL_MASSES_G[i], diff);
  }

  // Step 3: Compute final calibration parameters
  float calFactor_mV_per_50g = diffSum / (float)(NUM_CAL_POINTS - 1);
  float zeroBaseline_mV      = readings_mV[0] - calFactor_mV_per_50g; // Extrapolated 0 g baseline
  float sensitivity_mV_per_g = calFactor_mV_per_50g / MASS_STEP_G;

  Serial.println("\n--- FINAL CALIBRATION PARAMETERS ---");
  Serial.printf("const float ZERO_BASELINE_MV       = %.2ff; // Extrapolated 0 g (V_50g - CalFactor)\n", zeroBaseline_mV);
  Serial.printf("const float CAL_FACTOR_MV_PER_50G  = %.3ff;\n", calFactor_mV_per_50g);
  Serial.printf("const float SENSITIVITY_MV_PER_G   = %.4ff;\n", sensitivity_mV_per_g);
  Serial.println("==================================================");

  if (calFactor_mV_per_50g <= 0.01f) {
    Serial.println("WARNING: Calibration factor is <= 0. Check wiring or re-run.");
  }

  Serial.println("Calibration finished. Send 'c' + Enter to run again.");
}

// =======================================================
// 5. SETUP & IDLE LOOP
// =======================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  analogReadResolution(12);
  analogSetPinAttenuation(LOADCELL_ADC_PIN, ADC_11db);

  runFivePointCalibration();
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    flushSerialInput();

    if (cmd == 'c' || cmd == 'C') {
      runFivePointCalibration();
    }
  }
  delay(50);
}