#include "hall_sensor.h"
#include "config.h"
#include <Wire.h>
#include <Adafruit_MLX90393.h>
#include <math.h>

namespace {
  Adafruit_MLX90393 mlx;
  uint8_t activeAddr     = HALL_I2C_ADDR_DEFAULT;
  bool isHighRange       = HALL_DEFAULT_HIGH_RANGE;
  float fullScaleRangeMT = 25.0f;
  bool sensorReady       = false;

  uint8_t pingAddrWithErr(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission();
  }
}

bool initHallSensor(bool highRange) {
  Wire.begin(HALL_SDA_PIN, HALL_SCL_PIN);
  Wire.setClock(HALL_I2C_FREQ_HZ);
  delay(20);

  sensorReady = false;
  activeAddr  = HALL_I2C_ADDR_DEFAULT;

  // Try default 0x0C first, then other MLX90393 addresses (0x0D..0x0F, 0x18..0x1B)
  const uint8_t candidates[] = {HALL_I2C_ADDR_DEFAULT, 0x0D, 0x0E, 0x0F, 0x18, 0x19, 0x1A, 0x1B};
  for (uint8_t addr : candidates) {
    if (pingAddrWithErr(addr) == 0) {
      if (mlx.begin_I2C(addr, &Wire)) {
        activeAddr  = addr;
        sensorReady = true;
        break;
      } else {
        Serial.printf("# INFO: I2C ACK at 0x%02X, but Adafruit_MLX90393::begin_I2C() returned false.\n", addr);
      }
    }
  }

  if (!sensorReady) {
    Serial.printf("# ERROR: MLX90393 not initialized on SDA=%d, SCL=%d! Scanning full I2C bus...\n",
                  HALL_SDA_PIN, HALL_SCL_PIN);
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
      if (pingAddrWithErr(addr) == 0) {
        Serial.printf("#   Found I2C device at 0x%02X\n", addr);
      }
    }
    return false;
  }

  // Fast, low-noise filter setting (~3.0 ms conversion, fits cleanly inside 20 ms PID tick)
  mlx.setOversampling(MLX90393_OSR_1);
  mlx.setFilter(MLX90393_FILTER_2);
  mlx.setResolution(MLX90393_X, MLX90393_RES_16);
  mlx.setResolution(MLX90393_Y, MLX90393_RES_16);
  mlx.setResolution(MLX90393_Z, MLX90393_RES_16);

  setHallRange(highRange);

  Serial.printf("# MLX90393 ready at 0x%02X (Adafruit driver, Range=+-%.0f mT XY)\n",
                activeAddr, fullScaleRangeMT);
  return true;
}

bool setHallRange(bool highRange) {
  if (!sensorReady) return false;
  isHighRange = highRange;

  // Note: In Adafruit_MLX90393 enum, GAIN_5X is GAIN_SEL=0 (0.751 uT/LSB -> +-24.6 mT XY, +-39.6 mT Z)
  // and GAIN_1X is GAIN_SEL=7 (0.150 uT/LSB -> +-4.9 mT XY, +-7.9 mT Z).
  bool ok = false;
  if (isHighRange) {
    ok = mlx.setGain(MLX90393_GAIN_5X);
    fullScaleRangeMT = 25.0f;
  } else {
    ok = mlx.setGain(MLX90393_GAIN_1X);
    fullScaleRangeMT = 5.0f;
  }
  return ok;
}

float getHallFullScaleRangeMT() {
  return fullScaleRangeMT;
}

uint8_t getHallActiveAddress() {
  return activeAddr;
}

bool isHallConnected() {
  return sensorReady && (pingAddrWithErr(activeAddr) == 0);
}

HallReading readHallOnce() {
  HallReading out{0, 0, 0, 0, 0, false, false};
  if (!sensorReady) return out;

  float x_uT = 0.0f, y_uT = 0.0f, z_uT = 0.0f;
  if (!mlx.readData(&x_uT, &y_uT, &z_uT)) {
    return out;
  }

  out.bx_mT   = x_uT / 1000.0f;
  out.by_mT   = y_uT / 1000.0f;
  out.bz_mT   = z_uT / 1000.0f;
  out.bmag_mT = sqrtf(out.bx_mT * out.bx_mT + out.by_mT * out.by_mT + out.bz_mT * out.bz_mT);
  out.temp_C  = 25.0f;

  // Flag near-saturation (> 95% of full-scale XY or Z)
  const float satXY = fullScaleRangeMT * 0.95f;
  const float satZ  = fullScaleRangeMT * 1.50f;
  out.saturated = (fabsf(out.bx_mT) >= satXY) || (fabsf(out.by_mT) >= satXY) || (fabsf(out.bz_mT) >= satZ);
  out.valid     = true;
  return out;
}
