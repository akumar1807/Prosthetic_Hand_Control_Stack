#pragma once
#include <Arduino.h>

// ==========================================
// 1. PIN DEFINITIONS
// ==========================================
constexpr int RPWM_PIN          = 25; // BTS7960 Forward PWM
constexpr int LPWM_PIN          = 26; // BTS7960 Reverse PWM
constexpr int R_EN_PIN          = 18; // BTS7960 Right Enable
constexpr int L_EN_PIN          = 19; // BTS7960 Left Enable

constexpr int ENCODER_A_PIN     = 32; // Quadrature Channel A
constexpr int ENCODER_B_PIN     = 33; // Quadrature Channel B

constexpr int CURRENT_SENSE_PIN = 34; // ACS712 Analog Output (ADC1)

// ==========================================
// 2. DIRECTION & CALIBRATION CONSTANTS
// ==========================================
constexpr bool INVERT_MOTOR_DIRECTION = true;
constexpr bool INVERT_ENCODER_DIR     = true; // ACW = positive angle

constexpr float COUNTS_PER_REV        = 546.0f * 4.0f; // 2184 counts/rev (4x quadrature on A & B CHANGE)
constexpr float ACS712_SENSITIVITY    = 0.185f; // 5A module (use 0.156f if empirically calibrated)
constexpr float DIVIDER_SCALE         = 1.0f;   // 1.0 if no voltage divider; 0.6667 if 10k/20k divider
constexpr float CURRENT_LIMIT_AMPS    = 3.0f;  // Stall / overcurrent cutoff
constexpr float CURRENT_EMA_ALPHA     = 0.15f;

constexpr int ZERO_CAL_SAMPLES        = 2000;   // Startup zero-offset averaging
constexpr int RUNTIME_CURRENT_SAMPLES = 50;     // 50 x 200 us = 10 ms brush-noise window

// ==========================================
// 3. PID & EXPERIMENT DEFAULTS
// ==========================================
constexpr unsigned long PID_INTERVAL_MS   = 10;     // 50 Hz control loop
constexpr float INTEGRAL_LIMIT            = 150.0f; // Anti-windup clamp
constexpr float DERIVATIVE_LPF_CUTOFF_HZ  = 0.0f;  // First-order LPF cutoff for D-term (<= 0 disables)

constexpr float STEP_TARGET_DEG           = -360.0f; // Step amplitude (degrees)
constexpr unsigned long STEP_DURATION_MS  = 5000;   // 5 s step window

constexpr float SINE_AMPLITUDE_DEG        = -180.0f; // Peak-to-peak excursion (0 -> A -> 0)
constexpr float SINE_FREQ_HZ              = 0.5f;   // 0.5 Hz (period = 2.0 s)
constexpr unsigned long SINE_DURATION_MS  = 8000;   // 4 full cycles (discard cycle 1 in analysis)

constexpr unsigned long RETURN_DURATION_MS = 2500;  // 2.5 s return-to-home window