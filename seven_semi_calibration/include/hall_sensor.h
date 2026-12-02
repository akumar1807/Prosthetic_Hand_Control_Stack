#pragma once
#include <Arduino.h>

struct HallReading {
  float bx_mT;
  float by_mT;
  float bz_mT;
  float bmag_mT;
  float temp_C;
  bool saturated;
  bool valid;
};

struct HallAccumulator {
  double sumBx = 0.0;
  double sumBy = 0.0;
  double sumBz = 0.0;
  double sumBmag = 0.0;
  double sumSqBx = 0.0;
  double sumSqBy = 0.0;
  double sumSqBz = 0.0;
  double sumTemp = 0.0;
  int count = 0;
  bool anySaturated = false;

  void reset() {
    sumBx = sumBy = sumBz = sumBmag = 0.0;
    sumSqBx = sumSqBy = sumSqBz = 0.0;
    sumTemp = 0.0;
    count = 0;
    anySaturated = false;
  }

  void add(const HallReading &r) {
    if (!r.valid) return;
    sumBx   += r.bx_mT;
    sumBy   += r.by_mT;
    sumBz   += r.bz_mT;
    sumBmag += r.bmag_mT;
    sumSqBx += static_cast<double>(r.bx_mT) * r.bx_mT;
    sumSqBy += static_cast<double>(r.by_mT) * r.by_mT;
    sumSqBz += static_cast<double>(r.bz_mT) * r.bz_mT;
    sumTemp += r.temp_C;
    if (r.saturated) anySaturated = true;
    count++;
  }

  HallReading mean() const {
    HallReading out{0, 0, 0, 0, 0, anySaturated, count > 0};
    if (count > 0) {
      out.bx_mT   = static_cast<float>(sumBx / count);
      out.by_mT   = static_cast<float>(sumBy / count);
      out.bz_mT   = static_cast<float>(sumBz / count);
      out.bmag_mT = static_cast<float>(sumBmag / count);
      out.temp_C  = static_cast<float>(sumTemp / count);
    }
    return out;
  }

  float stdBmagApprox() const {
    if (count < 2) return 0.0f;
    double varX = (sumSqBx / count) - (sumBx / count) * (sumBx / count);
    double varY = (sumSqBy / count) - (sumBy / count) * (sumBy / count);
    double varZ = (sumSqBz / count) - (sumBz / count) * (sumBz / count);
    double totalVar = (varX > 0 ? varX : 0) + (varY > 0 ? varY : 0) + (varZ > 0 ? varZ : 0);
    return static_cast<float>(sqrt(totalVar));
  }
};

bool initHallSensor(bool highRange = true);
bool setHallRange(bool highRange);
float getHallFullScaleRangeMT();
uint8_t getHallActiveAddress();
bool isHallConnected();
HallReading readHallOnce();
