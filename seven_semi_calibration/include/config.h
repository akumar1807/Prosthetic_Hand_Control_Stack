#pragma once
#include <Arduino.h>

// ==========================================
// 1. PIN DEFINITIONS (From Unloaded_PID_Tracking + 7Semi I2C)
// ==========================================
constexpr int RPWM_PIN          = 25; // BTS7960 Forward PWM
constexpr int LPWM_PIN          = 26; // BTS7960 Reverse PWM
constexpr int R_EN_PIN          = 18; // BTS7960 Right Enable
constexpr int L_EN_PIN          = 19; // BTS7960 Left Enable

constexpr int ENCODER_A_PIN     = 32; // Quadrature Channel A
constexpr int ENCODER_B_PIN     = 33; // Quadrature Channel B

constexpr int CURRENT_SENSE_PIN = 34; // ACS712 Analog Output (ADC1)

constexpr int HALL_SDA_PIN      = 23; // 7Semi MLX90393 I2C SDA
constexpr int HALL_SCL_PIN      = 22; // 7Semi MLX90393 I2C SCL

// ==========================================
// 2. MOTOR, ENCODER & CURRENT SENSOR CONSTANTS
// ==========================================
constexpr bool INVERT_MOTOR_DIRECTION   = true;
constexpr bool INVERT_ENCODER_DIR       = true;   // ACW = positive angle

constexpr float COUNTS_PER_REV          = 546.0f * 4.0f; // 2184 counts/rev (4x quadrature on A & B CHANGE)
constexpr float ACS712_SENSITIVITY      = 0.185f; // 5A module (V/A)
constexpr float DIVIDER_SCALE           = 1.0f;   // 1.0 if no voltage divider
constexpr float CURRENT_LIMIT_AMPS      = 3.0f;   // Stall / overcurrent cutoff
constexpr float CURRENT_EMA_ALPHA       = 0.15f;

constexpr int ZERO_CAL_SAMPLES          = 2000;   // Startup zero-offset averaging
constexpr int RUNTIME_CURRENT_SAMPLES   = 10;     // 10 x 100 us = 1.0 ms window inside 10 ms (100 Hz) loop

// ==========================================
// 3. 7SEMI MLX90393 3D HALL SENSOR CONFIGURATION
// ==========================================
constexpr uint8_t HALL_I2C_ADDR_DEFAULT = 0x0C;   // Default 7-bit I2C address for MLX90393 (A0=0, A1=0)
constexpr uint32_t HALL_I2C_FREQ_HZ     = 100000; // 100 kHz Standard-Mode I2C (jumper-wire safe)
constexpr bool HALL_DEFAULT_HIGH_RANGE  = true;   // true = GAIN_SEL=0 (+-25/40 mT), false = GAIN_SEL=7 (+-5/8 mT)

// ==========================================
// 4. PULLEY KINEMATICS & CALIBRATION DEFAULTS
// ==========================================
constexpr float DEFAULT_PULLEY_DIAM_MM  = 9.2f;   // Effective pulley pitch diameter (mm)
constexpr float DEFAULT_PULL_DIR_SIGN   = -1.0f;  // -1.0f matches negative target deg in Unloaded_PID_Tracking

constexpr float DEFAULT_MAX_TRAVEL_MM   = 20.0f;  // Sweep upper bound (mm)
constexpr float DEFAULT_STEP_MM         = 5.0f;   // Default step increment (0, 5, 10, 15, 20 mm)
constexpr float HARD_MAX_TRAVEL_MM      = 50.0f;  // Software safety clamp on travel commands

// ==========================================
// 5. PID & SETTLING / SAMPLING PARAMETERS
// ==========================================
constexpr unsigned long PID_INTERVAL_MS = 10;     // 100 Hz control loop (enabled by 4x encoder resolution)
constexpr float DEFAULT_KP              = 3.0f;
constexpr float DEFAULT_KI              = 0.03f;
constexpr float DEFAULT_KD              = 0.05f;
constexpr float INTEGRAL_LIMIT          = 1500.0f; // Allows Ki*e_int up to +-45 PWM under spring load
constexpr int RETURN_HOME_PWM_LIMIT     = 120;     // Gentle PWM clamp when returning to 0 mm

constexpr float SETTLE_TOLERANCE_DEG         = 2.0f;  // +-2.0 deg (~0.16 mm on 9.2 mm pulley)
constexpr unsigned long SETTLE_HOLD_MS       = 500;   // Must stay within tolerance for 500 ms
constexpr unsigned long SETTLE_TIMEOUT_MS    = 4000;  // Max wait per step before sampling steady state
constexpr unsigned long DEFAULT_SAMPLE_MS    = 1000;  // Default raw MLX90393 recording duration per point (1.0 s)
