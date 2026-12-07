// Barkhan's Pathing - drivetrains: turn (forward, strafe, turn) powers into
// motor powers. Mecanum mixing and power scaling follow Pedro Pathing 3.
// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing, BSD-3-Clause.
#pragma once
#include "Hal.h"
#include "RPMath.h"

namespace bp {

struct DrivePowers {
  float forward = 0, strafe = 0, turn = 0;
  DrivePowers() = default;
  DrivePowers(float f, float s, float t) : forward(f), strafe(s), turn(t) {}
};

class Drivetrain {
 public:
  virtual ~Drivetrain() = default;
  // manual=true: motors brake at zero power (driver control); false: coast.
  virtual void drive(const DrivePowers& p, bool manual) = 0;
  virtual void stop(bool brake) = 0;
  // Largest s in [0,1] so that current + s*delta keeps every wheel within +-1.
  virtual float maxScaling(const DrivePowers& current, const DrivePowers& delta) const = 0;
  virtual bool holonomic() const = 0;
  virtual int wheelCount() const = 0;
  virtual float wheelPower(int i) const = 0;
  virtual float interpolateVelocity(float xr, float yr, float theta) const = 0;
  float interpolateAcceleration(float xr, float yr, float theta) const {
    float c = std::fabs(std::cos(theta)), s = std::fabs(std::sin(theta));
    return 1.0f / (c * c * c / xr + s * s * s / yr + 1e-9f);
  }
  float maxPower = 1.0f;  // overall limit
};

class MecanumDrive : public Drivetrain {
 public:
  // order: front-left, front-right, back-left, back-right
  MecanumDrive(IMotor* fl, IMotor* fr, IMotor* bl, IMotor* br) : m_{fl, fr, bl, br} {}
  static void mix(const DrivePowers& p, float out[4]) {
    out[0] = p.forward - p.strafe - p.turn;
    out[1] = p.forward + p.strafe + p.turn;
    out[2] = p.forward + p.strafe - p.turn;
    out[3] = p.forward - p.strafe + p.turn;
  }
  void drive(const DrivePowers& p, bool manual) override {
    float w[4];
    mix(p, w);
    float mx = 1.0f;
    for (float v : w) mx = std::fmax(mx, std::fabs(v));
    for (int i = 0; i < 4; ++i) {
      w_[i] = w[i] / mx * maxPower;
      if (m_[i]) {
        m_[i]->setZeroBrake(manual);
        m_[i]->setPower(w_[i]);
      }
    }
  }
  void stop(bool brake) override {
    for (int i = 0; i < 4; ++i) {
      w_[i] = 0;
      if (m_[i]) { m_[i]->setZeroBrake(brake); m_[i]->setPower(0); }
    }
  }
  float maxScaling(const DrivePowers& cur, const DrivePowers& delta) const override {
    float a[4], b[4], lambda = 1.0f;
    mix(cur, a);
    mix(delta, b);
    for (int i = 0; i < 4; ++i) {
      if (std::fabs(b[i]) < 1e-9f) continue;
      float t1 = (1.0f - a[i]) / b[i], t2 = (-1.0f - a[i]) / b[i];
      if (t1 >= 0 && t1 < lambda) lambda = t1;
      if (t2 >= 0 && t2 < lambda) lambda = t2;
    }
    return clampf(lambda, 0, 1);
  }
  bool holonomic() const override { return true; }
  int wheelCount() const override { return 4; }
  float wheelPower(int i) const override { return w_[i]; }
  float interpolateVelocity(float xr, float yr, float theta) const override {
    return 1.0f / (std::fabs(std::cos(theta)) / xr + std::fabs(std::sin(theta)) / yr + 1e-9f);
  }

 private:
  IMotor* m_[4];
  float w_[4] = {0, 0, 0, 0};
};

// Tank / differential drive: strafe is ignored. Motors: left, right, left2, right2.
class TankDrive : public Drivetrain {
 public:
  TankDrive(IMotor* l, IMotor* r, IMotor* l2 = nullptr, IMotor* r2 = nullptr) : m_{l, r, l2, r2} {}
  void drive(const DrivePowers& p, bool manual) override {
    float l = p.forward - p.turn, r = p.forward + p.turn;
    float mx = std::fmax(1.0f, std::fmax(std::fabs(l), std::fabs(r)));
    w_[0] = l / mx * maxPower;
    w_[1] = r / mx * maxPower;
    for (int i = 0; i < 4; ++i)
      if (m_[i]) { m_[i]->setZeroBrake(manual); m_[i]->setPower(w_[i % 2]); }
  }
  void stop(bool brake) override {
    w_[0] = w_[1] = 0;
    for (auto* m : m_)
      if (m) { m->setZeroBrake(brake); m->setPower(0); }
  }
  float maxScaling(const DrivePowers& cur, const DrivePowers& delta) const override {
    float a[2] = {cur.forward - cur.turn, cur.forward + cur.turn};
    float b[2] = {delta.forward - delta.turn, delta.forward + delta.turn};
    float lambda = 1.0f;
    for (int i = 0; i < 2; ++i) {
      if (std::fabs(b[i]) < 1e-9f) continue;
      float t1 = (1.0f - a[i]) / b[i], t2 = (-1.0f - a[i]) / b[i];
      if (t1 >= 0 && t1 < lambda) lambda = t1;
      if (t2 >= 0 && t2 < lambda) lambda = t2;
    }
    return clampf(lambda, 0, 1);
  }
  bool holonomic() const override { return false; }
  int wheelCount() const override { return 2; }
  float wheelPower(int i) const override { return w_[i]; }
  float interpolateVelocity(float xr, float yr, float theta) const override {
    (void)yr;
    return xr * std::fmax(std::fabs(std::cos(theta)), 0.05f);
  }

 private:
  IMotor* m_[4];
  float w_[2] = {0, 0};
};

}  // namespace bp
