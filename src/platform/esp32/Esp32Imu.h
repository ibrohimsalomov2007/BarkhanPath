// Barkhan's Pathing - IMU drivers over I2C (Arduino Wire): BNO055, MPU6050.
#pragma once
#if defined(ESP32)
#include <Arduino.h>

#include "../../core/Config.h"
#include "../../core/Hal.h"
#include "../../core/RPMath.h"

namespace bp {

class Esp32Imu : public IImu {
 public:
  // Starts the IMU. The robot must be still for about a second (MPU6050 gyro calibration).
  bool begin(const ImuConfig& cfg);
  bool ok() const override { return ok_; }
  void update() override;
  float heading() override { return heading_; }
  const char* name() const;

 private:
  bool write8(uint8_t reg, uint8_t v);
  bool read(uint8_t reg, uint8_t* buf, size_t n);
  ImuType type_ = ImuType::None;
  uint8_t addr_ = 0;
  bool ok_ = false;
  float heading_ = 0, lastRaw_ = 0, bias_ = 0;
  bool first_ = true;
  uint32_t lastUs_ = 0;
};

}  // namespace bp
#endif
