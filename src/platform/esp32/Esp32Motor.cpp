#if defined(ESP32)
#include "Esp32Motor.h"

#include <Arduino.h>

namespace bp {

static const int kBits = 10;
static const int kMax = (1 << kBits) - 1;
#if ESP_ARDUINO_VERSION_MAJOR < 3
static int sNextChannel = 0;
#endif

bool Esp32Motor::attachPwm(int pin, int slot) {
  if (pin < 0) return false;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttach(pin, freq_, kBits)) {
    Serial.printf("[Barkhan's Pathing] no PWM channel left for pin %d\n", pin);
    return false;
  }
#else
  if (sNextChannel >= 16) return false;
  ch_[slot] = sNextChannel++;
  ledcSetup(ch_[slot], freq_, kBits);
  ledcAttachPin(pin, ch_[slot]);
#endif
  pin_[slot] = pin;
  pwm(slot, 0);
  return true;
}

void Esp32Motor::pwm(int slot, float duty) {
  if (pin_[slot] < 0) return;
  uint32_t d = (uint32_t)(clampf(duty, 0, 1) * kMax + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin_[slot], d);
#else
  ledcWrite(ch_[slot], d);
#endif
}

void Esp32Motor::out(int pin, bool high) {
  if (pin >= 0) digitalWrite(pin, high ? HIGH : LOW);
}

static void lowOut(int pin) {
  if (pin < 0) return;
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

bool Esp32Motor::begin(const MotorConfig& cfg, uint32_t freq, bool slowDecay) {
  c_ = cfg;
  freq_ = freq ? freq : 20000;
  slow_ = slowDecay;
  switch (c_.driver) {
    case DriverType::PwmDir:  // e.g. Cytron MD10C: PWM low already brakes
      lowOut(c_.pinA);
      ok_ = c_.pinA >= 0 && attachPwm(c_.pinPwm, 0);
      break;
    case DriverType::EnIn1In2:
      lowOut(c_.pinPwm);
      if (slow_) {
        // EN held high, PWM on IN1/IN2 with the other input high: drive/brake
        // (works on TB6612, L298N and L293D)
        ok_ = c_.pinPwm >= 0 && attachPwm(c_.pinA, 1) && attachPwm(c_.pinB, 2);
        if (!ok_) {  // not enough PWM channels: fall back to EN PWM
          Serial.println("[Barkhan's Pathing] falling back to EN PWM (coast decay)");
          slow_ = false;
        }
      }
      if (!slow_) {
        lowOut(c_.pinA);
        lowOut(c_.pinB);
        ok_ = c_.pinA >= 0 && c_.pinB >= 0 && attachPwm(c_.pinPwm, 0);
      }
      break;
    case DriverType::DualPwm:
      ok_ = attachPwm(c_.pinA, 1) && attachPwm(c_.pinB, 2);
      break;
  }
  if (!ok_) Serial.println("[Barkhan's Pathing] Motor not set up: check its pins on the Setup page");
  return ok_;
}

void Esp32Motor::setPower(float p) {
  if (!ok_) return;
  p = clampf(p, -1, 1);
  if (c_.inverted) p = -p;
  float duty = std::fabs(p);
  bool zero = duty < 0.002f;
  switch (c_.driver) {
    case DriverType::PwmDir:
      out(c_.pinA, p >= 0);
      pwm(0, duty);
      break;
    case DriverType::EnIn1In2:
      if (slow_) {
        out(c_.pinPwm, !(zero && !brake_));  // EN low only to coast
        if (zero) { pwm(1, brake_ ? 1 : 0); pwm(2, brake_ ? 1 : 0); }
        else if (p > 0) { pwm(1, 1); pwm(2, 1 - duty); }   // IN1 high, IN2 low for `duty` of the time
        else { pwm(1, 1 - duty); pwm(2, 1); }
      } else {
        bool brk = zero && brake_;
        out(c_.pinA, p > 0 || brk);
        out(c_.pinB, p < 0 || brk);
        pwm(0, brk ? 1 : duty);
      }
      break;
    case DriverType::DualPwm:
      if (zero) { pwm(1, brake_ ? 1 : 0); pwm(2, brake_ ? 1 : 0); }
      else if (slow_) {
        if (p > 0) { pwm(1, 1); pwm(2, 1 - duty); }
        else { pwm(1, 1 - duty); pwm(2, 1); }
      } else {
        pwm(1, p > 0 ? duty : 0);
        pwm(2, p < 0 ? duty : 0);
      }
      break;
  }
}

}  // namespace bp
#endif
