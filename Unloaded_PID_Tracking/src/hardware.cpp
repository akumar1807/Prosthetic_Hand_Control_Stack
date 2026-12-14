#include "hardware.h"
#include "config.h"
#include <driver/gpio.h>

namespace {
  volatile long encoderCounts       = 0;
  volatile uint8_t lastEncodedState = 0;
  float zeroCurrentVoltage_mV       = 2500.0f;
  float filteredCurrentAmps         = 0.0f;
  portMUX_TYPE synch                = portMUX_INITIALIZER_UNLOCKED;

  // 4x quadrature state transition table indexed by (prevState << 2) | currState
  // State encoding: (A << 1) | B
  // Preserves original direction convention: A rising with B=0 => +1, A rising with B=1 => -1
  DRAM_ATTR const int8_t QEM_TABLE[16] = {
       0, -1,  1,  0,
       1,  0,  0, -1,
      -1,  0,  0,  1,
       0,  1, -1,  0
  };

  void IRAM_ATTR readEncoderISR() {
    portENTER_CRITICAL_ISR(&synch);
    uint8_t stateA    = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_PIN)));
    uint8_t stateB    = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_PIN)));
    uint8_t currState = (stateA << 1) | stateB;

    int8_t step = QEM_TABLE[(lastEncodedState << 2) | currState];
    lastEncodedState = currState;

    if (INVERT_ENCODER_DIR) {
      step = -step;
    }
    encoderCounts += step;
    portEXIT_CRITICAL_ISR(&synch);
  }
}

void initHardware() {
  pinMode(R_EN_PIN, OUTPUT);
  pinMode(L_EN_PIN, OUTPUT);
  pinMode(RPWM_PIN, OUTPUT);
  pinMode(LPWM_PIN, OUTPUT);

  setMotorPWM(0);

  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);

  uint8_t initA    = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_PIN)));
  uint8_t initB    = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_PIN)));
  lastEncodedState = (initA << 1) | initB;

  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), readEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_PIN), readEncoderISR, CHANGE);

  analogReadResolution(12);
  analogSetPinAttenuation(CURRENT_SENSE_PIN, ADC_11db);

  calibrateCurrentSensor();
}

void setMotorPWM(int pwmValue) {
  pwmValue = constrain(pwmValue, -255, 255);

  if (INVERT_MOTOR_DIRECTION) {
    pwmValue = -pwmValue;
  }

  digitalWrite(R_EN_PIN, HIGH);
  digitalWrite(L_EN_PIN, HIGH);

  if (pwmValue > 0) {
    analogWrite(LPWM_PIN, 0);
    analogWrite(RPWM_PIN, pwmValue);
  } else if (pwmValue < 0) {
    analogWrite(RPWM_PIN, 0);
    analogWrite(LPWM_PIN, -pwmValue);
  } else {
    analogWrite(RPWM_PIN, 0);
    analogWrite(LPWM_PIN, 0);
  }
}

void calibrateCurrentSensor() {
  Serial.println("Calibrating ACS712 (Motor OFF)...");
  setMotorPWM(0);
  delay(500);

  double sum_mV = 0.0;
  for (int i = 0; i < ZERO_CAL_SAMPLES; i++) {
    sum_mV += static_cast<double>(analogReadMilliVolts(CURRENT_SENSE_PIN));
    delayMicroseconds(500);
  }
  zeroCurrentVoltage_mV = static_cast<float>(sum_mV / ZERO_CAL_SAMPLES);
  filteredCurrentAmps   = 0.0f;
  Serial.printf("Zero-Point = %.3f mV\n", zeroCurrentVoltage_mV);
}

float readCurrentSensor() {
  double mVSum = 0.0;
  for (int i = 0; i < RUNTIME_CURRENT_SAMPLES; i++) {
    mVSum += static_cast<double>(analogReadMilliVolts(CURRENT_SENSE_PIN));
    delayMicroseconds(200);
  }

  float avgPin_mV   = static_cast<float>(mVSum / RUNTIME_CURRENT_SAMPLES);
  float deltaPin_V  = (avgPin_mV - zeroCurrentVoltage_mV) / 1000.0f;
  float instantAmps = (deltaPin_V / DIVIDER_SCALE) / ACS712_SENSITIVITY;

  filteredCurrentAmps = (CURRENT_EMA_ALPHA * instantAmps) +
                        ((1.0f - CURRENT_EMA_ALPHA) * filteredCurrentAmps);
  return filteredCurrentAmps;
}

long getEncoderCounts() {
  long counts = 0;
  portENTER_CRITICAL(&synch);
  counts = encoderCounts;
  portEXIT_CRITICAL(&synch);
  return counts;
}

float getEncoderAngleDeg() {
  return (static_cast<float>(getEncoderCounts()) / COUNTS_PER_REV) * 360.0f;
}

void resetEncoder() {
  portENTER_CRITICAL(&synch);
  encoderCounts    = 0;
  uint8_t stateA   = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_PIN)));
  uint8_t stateB   = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_PIN)));
  lastEncodedState = (stateA << 1) | stateB;
  portEXIT_CRITICAL(&synch);
}