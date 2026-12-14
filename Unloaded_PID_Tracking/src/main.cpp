#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "hardware.h"

enum class TestMode { IDLE, STEP, SINE, RETURN_HOME };

// ==========================================
// 1. PID STATE VARIABLES
// ==========================================
float Kp = 3.0f;
float Ki = 0.03f;   // Non-zero Ki eliminates gravity droop under load
float Kd = 0.05f;

float e_prev     = 0.0f;
float e_int      = 0.0f;
float e_der_filt = 0.0f;

TestMode currentMode        = TestMode::IDLE;
unsigned long prevTime      = 0;
unsigned long testStartTime = 0;
unsigned long testDuration  = 0;

void startTest(TestMode mode, unsigned long durationMs) {
  currentMode   = mode;
  testDuration  = durationMs;
  e_int         = 0.0f;
  e_prev        = 0.0f;
  e_der_filt    = 0.0f;
  testStartTime = millis();
  prevTime      = testStartTime;
}

void handleSerialCommands() {
  if (Serial.available() <= 0) return;

  String input = Serial.readStringUntil('\n');
  input.trim();
  Serial.println("ACK:" + input);

  if (input.equalsIgnoreCase("x")) {
    setMotorPWM(0);
    currentMode = TestMode::IDLE;
    Serial.println("END");
  }
  else if (input.startsWith("g,") || input.startsWith("G,")) {
    int c1 = input.indexOf(',');
    int c2 = input.indexOf(',', c1 + 1);
    int c3 = input.indexOf(',', c2 + 1);
    if (c1 > 0 && c2 > 0 && c3 > 0) {
      Kp = input.substring(c1 + 1, c2).toFloat();
      Ki = input.substring(c2 + 1, c3).toFloat();
      Kd = input.substring(c3 + 1).toFloat();
      Serial.printf("GAINS,%.3f,%.3f,%.3f\n", Kp, Ki, Kd);
    }
  }
  else if (input.equalsIgnoreCase("z")) {
    setMotorPWM(0);
    currentMode = TestMode::IDLE;
    resetEncoder();
    Serial.println("ZEROED");
  }
  else if (input.equalsIgnoreCase("s")) {
    startTest(TestMode::STEP, STEP_DURATION_MS);
  }
  else if (input.equalsIgnoreCase("w")) {
    startTest(TestMode::SINE, SINE_DURATION_MS);
  }
  else if (input.equalsIgnoreCase("r")) {
    startTest(TestMode::RETURN_HOME, RETURN_DURATION_MS);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  initHardware();
  Serial.println("READY: Commands -> s (Step), w (Sine), r (Home), z (Zero), x (Stop), g,Kp,Ki,Kd");
}

void loop() {
  handleSerialCommands();

  if (currentMode == TestMode::IDLE) return;

  unsigned long now   = millis();
  unsigned long dt_ms = now - prevTime;
  if (dt_ms < PID_INTERVAL_MS) return;

  float dt = dt_ms / 1000.0f;
  prevTime = now;

  // 1. Supervisory Stall / Overcurrent Protection
  float currentAmps = readCurrentSensor();
  if (fabsf(currentAmps) >= CURRENT_LIMIT_AMPS) {
    setMotorPWM(0);
    currentMode = TestMode::IDLE;
    Serial.println("ERROR: Overcurrent/Stall");
    return;
  }

  // 2. Reference Trajectory Generation
  unsigned long elapsed_ms = now - testStartTime;
  float t_sec = elapsed_ms / 1000.0f;
  float setpoint_deg = 0.0f;

  if (currentMode == TestMode::STEP) {
    setpoint_deg = STEP_TARGET_DEG;
  } else if (currentMode == TestMode::SINE) {
    // Smooth cosine-shifted sine: starts at 0 deg with zero initial velocity
    setpoint_deg = (SINE_AMPLITUDE_DEG / 2.0f) * (1.0f - cosf(2.0f * PI * SINE_FREQ_HZ * t_sec));
  } else if (currentMode == TestMode::RETURN_HOME) {
    setpoint_deg = 0.0f;
  }

  // 3. PID Computation with Anti-Windup
  float actual_deg = getEncoderAngleDeg();
  float e = setpoint_deg - actual_deg;

  e_int = constrain(e_int + (e * dt), -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  float e_der_raw = (e - e_prev) / dt;
  e_prev = e;

  if (DERIVATIVE_LPF_CUTOFF_HZ > 0.0f) {
    float tau   = 1.0f / (2.0f * PI * DERIVATIVE_LPF_CUTOFF_HZ);
    float alpha = dt / (tau + dt);
    e_der_filt  = (alpha * e_der_raw) + ((1.0f - alpha) * e_der_filt);
  } else {
    e_der_filt = e_der_raw;
  }

  float u = (Kp * e) + (Ki * e_int) + (Kd * e_der_filt);
  // setMotorPWM(static_cast<int>(u));
  // In src/main.cpp, inside loop() for TestMode::RETURN_HOME:
  int pwmOut = static_cast<int>(u);
  if (currentMode == TestMode::RETURN_HOME) {
    pwmOut = constrain(pwmOut, -120, 120); // Gentle return speed
  }
  setMotorPWM(pwmOut);

  // 4. Stream CSV Telemetry: Time_ms, Setpoint_deg, Actual_deg, Current_A
  Serial.printf("%lu,%.2f,%.2f,%.3f\n", elapsed_ms, setpoint_deg, actual_deg, currentAmps);

  // 5. Auto-Stop at End of Window
  if (elapsed_ms >= testDuration) {
    setMotorPWM(0);
    currentMode = TestMode::IDLE;
    Serial.println("END");
  }
}