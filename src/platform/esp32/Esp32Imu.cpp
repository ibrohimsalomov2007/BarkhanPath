#if defined(ESP32)
#include "Esp32Imu.h"

#include <Wire.h>

namespace bp {

bool Esp32Imu::write8(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool Esp32Imu::read(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr_, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; ++i) buf[i] = Wire.read();
  return true;
}

static bool present(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

const char* Esp32Imu::name() const {
  return type_ == ImuType::BNO055 ? "BNO055" : type_ == ImuType::MPU6050 ? "MPU6050" : "none";
}

bool Esp32Imu::begin(const ImuConfig& cfg) {
  type_ = cfg.type;
  if (type_ == ImuType::None) return false;
  Wire.begin(cfg.sda, cfg.scl, 400000);
  uint8_t id = 0;
  if (type_ == ImuType::BNO055) {
    addr_ = present(0x28) ? 0x28 : 0x29;
    delay(650);  // BNO055 boot time
    if (!read(0x00, &id, 1) || id != 0xA0) {
      Serial.println("[Barkhan's Pathing] BNO055 not found: check SDA/SCL pins and the address jumper");
      return false;
    }
    write8(0x3D, 0x00);  // config mode
    delay(25);
    write8(0x3E, 0x00);  // normal power
    write8(0x07, 0x00);  // register page 0
    write8(0x3B, 0x00);  // units: degrees
    write8(0x3D, 0x08);  // IMU mode: gyro + accel fusion, no magnetometer (indoor-safe)
    delay(30);
  } else {
    addr_ = present(0x68) ? 0x68 : 0x69;
    if (!read(0x75, &id, 1) || id == 0x00 || id == 0xFF) {
      Serial.println("[Barkhan's Pathing] MPU6050 not found: check SDA/SCL pins");
      return false;
    }
    write8(0x6B, 0x01);  // wake up, gyro X clock
    write8(0x1A, 0x03);  // 44 Hz low-pass
    write8(0x1B, 0x08);  // +-500 deg/s
    delay(100);
    // gyro bias: keep the robot still
    double sum = 0;
    int n = 0;
    for (int i = 0; i < 200; ++i) {
      uint8_t b[2];
      if (read(0x47, b, 2)) { sum += (int16_t)((b[0] << 8) | b[1]); ++n; }
      delay(5);
    }
    bias_ = n ? (float)(sum / n) : 0;
  }
  ok_ = true;
  first_ = true;
  lastUs_ = micros();
  update();
  Serial.printf("[Barkhan's Pathing] %s IMU ready\n", name());
  return true;
}

void Esp32Imu::update() {
  if (!ok_) return;
  uint8_t b[2];
  if (type_ == ImuType::BNO055) {
    if (!read(0x1A, b, 2)) return;
    float deg = (int16_t)(b[0] | (b[1] << 8)) / 16.0f;  // clockwise 0..360
    float raw = -deg2rad(deg);                            // counter-clockwise
    if (first_) { lastRaw_ = raw; first_ = false; }
    heading_ += wrapAngle(raw - lastRaw_);
    lastRaw_ = raw;
  } else {
    uint32_t now = micros();
    float dt = (now - lastUs_) * 1e-6f;
    lastUs_ = now;
    if (!read(0x47, b, 2)) return;
    float rate = ((int16_t)((b[0] << 8) | b[1]) - bias_) / 65.5f;  // deg/s, CCW positive
    if (std::fabs(rate) < 0.05f) rate = 0;
    if (dt > 0 && dt < 0.2f) heading_ += deg2rad(rate) * dt;
  }
}

}  // namespace bp
#endif
