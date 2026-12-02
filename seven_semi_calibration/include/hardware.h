#pragma once
#include <Arduino.h>

void initHardware();
void setMotorPWM(int pwmValue);
void releaseMotorCoast();
void calibrateCurrentSensor();
float readCurrentSensor();
long getEncoderCounts();
float getEncoderAngleDeg();
void resetEncoder();
