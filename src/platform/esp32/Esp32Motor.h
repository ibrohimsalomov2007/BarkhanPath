// Barkhan's Pathing - ESP32 motor output (LEDC PWM) with brake / coast and
// slow-decay PWM, so commanding less power than the motor's current speed
// actively brakes it (what Foresight's braking model expects).
#pragma once
#if defined(ESP32)
#include "../../core/Config.h"
#include "../../core/Hal.h"
#include "../../core/RPMath.h"

namespace bp {

class Esp32Motor : public IMotor {
 public:
  bool begin(const MotorConfig& cfg, uint32_t pwmFreq, bool slowDecay);
  void setPower(float power) override;
  void setZeroBrake(bool brake) override { brake_ = brake; }
  bool ok() const { return ok_; }
  bool slowDecay() const { return slow_; }

 private:
  bool attachPwm(int pin, int slot);
  void pwm(int slot, float duty);
  void out(int pin, bool high);
  MotorConfig c_;
  bool ok_ = false, slow_ = true, brake_ = true;
  uint32_t freq_ = 20000;
  int pin_[3] = {-1, -1, -1};  // PWM slot -> pin
  int ch_[3] = {-1, -1, -1};   // LEDC channel (arduino-esp32 2.x only)
};

}  // namespace bp
#endif
