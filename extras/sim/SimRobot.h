// A simple physical robot for testing Barkhan's Pathing on a PC.
// Mecanum or tank chassis; motors with back-EMF (slow-decay drivers brake when
// commanded below their speed), Coulomb + viscous friction, odometry pods,
// drive encoders and an IMU.
#pragma once
#include <cmath>
#include <random>

#include "../../src/core/Hal.h"
#include "../../src/core/RPMath.h"

namespace sim {
using namespace bp;

struct Motor : IMotor {
  float p = 0;
  bool brake = true;
  void setPower(float x) override { p = clampf(x, -1, 1); }
  void setZeroBrake(bool b) override { brake = b; }
};
struct Encoder : IEncoder {
  double pos = 0;  // meters along the pod/wheel direction
  double tpm = 13263, sign = 1;
  int32_t ticks() override { return (int32_t)std::floor(pos * tpm * sign); }
};
struct Imu : IImu {
  double h = 0;
  float sign = 1;
  bool ok() const override { return true; }
  float heading() override { return (float)(sign * h); }
};

struct Robot {
  bool mecanum = true;
  // chassis
  double mass = 4.0, inertia = 0.06, k = 0.25;  // k = lx+ly (mecanum) or half track (tank)
  double vFree = 1.2;                           // wheel speed at full power (m/s)
  double kF = 6.0;                              // N per (m/s) of wheel speed error
  double strafeEff = 0.8;
  double fricX = 1.2, fricY = 1.4, fricW = 3.0;  // Coulomb decel (m/s^2, rad/s^2)
  double viscX = 0.4, viscY = 0.6, viscW = 0.6;
  // state (field)
  double x = 0, y = 0, h = 0, vx = 0, vy = 0, w = 0;  // vx, vy robot frame
  Motor m[4];
  // sensors: pods at robot-frame positions, measuring along x (fwd) or y (strafe)
  Encoder enc[3];
  double podX[3] = {0, 0, -0.06}, podY[3] = {0.09, -0.09, 0};
  bool podAlongY[3] = {false, false, true};
  bool driveEncoders = false;  // tank: enc0/1 are the left/right wheels
  Imu imu;
  std::mt19937 rng{7};

  // "hand" forces for the localizer tuners: target robot-frame velocities
  bool pushing = false;
  double pushVx = 0, pushVy = 0, pushW = 0;

  static double fric(double v, double c, double dt) {
    double d = c * dt;
    return std::fabs(v) <= d ? -v : -std::copysign(d, v);
  }
  double wheelForce(const Motor& mo, double wheelV) const {
    if (mo.p == 0 && !mo.brake) return 0;           // coasting: no current
    return kF * (mo.p * vFree - wheelV);             // slow decay: drives or brakes
  }

  void step(double dt) {
    if (pushing) {
      vx = pushVx; vy = pushVy; w = pushW;
    } else if (mecanum) {
      double vw[4] = {vx - vy - w * k, vx + vy + w * k, vx + vy - w * k, vx - vy + w * k};
      double f[4];
      for (int i = 0; i < 4; ++i) f[i] = wheelForce(m[i], vw[i]);
      double Fx = f[0] + f[1] + f[2] + f[3];
      double Fy = (-f[0] + f[1] + f[2] - f[3]) * strafeEff;
      double T = k * (-f[0] + f[1] - f[2] + f[3]);
      vx += (Fx / mass - viscX * vx) * dt; vx += fric(vx, fricX, dt);
      vy += (Fy / mass - viscY * vy) * dt; vy += fric(vy, fricY, dt);
      w += (T * 0.25 / inertia - viscW * w) * dt; w += fric(w, fricW, dt);
    } else {
      double vl = vx - w * k, vr = vx + w * k;
      double fl = 2 * wheelForce(m[0], vl), fr = 2 * wheelForce(m[1], vr);
      double Fx = fl + fr, T = k * (fr - fl);
      vx += (Fx / mass - viscX * vx) * dt; vx += fric(vx, fricX, dt);
      w += (T * 0.25 / inertia - viscW * w) * dt; w += fric(w, fricW, dt);
      vy = 0;
    }
    // integrate pose (robot-frame twist)
    double dth = w * dt;
    Vec2 d = poseExpDelta((float)(vx * dt), (float)(vy * dt), (float)dth, (float)h);
    x += d.x; y += d.y; h += dth;
    // sensors
    if (driveEncoders) {
      enc[0].pos += (vx - w * k) * dt;
      enc[1].pos += (vx + w * k) * dt;
    } else {
      for (int i = 0; i < 3; ++i) {
        double v = podAlongY[i] ? (vy + w * podX[i]) : (vx - w * podY[i]);
        enc[i].pos += v * dt;
      }
    }
    imu.h = h;
  }
};

}  // namespace sim
