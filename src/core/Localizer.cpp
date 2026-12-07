// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing, BSD-3-Clause.
#include "Localizer.h"

namespace bp {

void Localizer::configure(const LocalizerConfig& c, IEncoder* e0, IEncoder* e1, IEncoder* e2, IImu* imu,
                          bool imuInverted) {
  apply(c, imuInverted);
  enc_[0] = e0;
  enc_[1] = e1;
  enc_[2] = e2;
  imu_ = imu;
  useImu_ = imu != nullptr && imu->ok() && c.type != LocalizerType::ThreeWheel;
  first_ = true;
}

void Localizer::setPose(const Pose& p) {
  st_.pose = p;
  st_.pose.heading = wrapAngle(p.heading);
}

void Localizer::update(float dt) {
  for (int i = 0; i < 3; ++i) raw_[i] = enc_[i] ? enc_[i]->ticks() : 0;
  if (imu_) {
    imu_->update();
    imuNow_ = imuSign_ * imu_->heading();
  }
  if (first_) {
    for (int i = 0; i < 3; ++i) last_[i] = raw_[i];
    imuLast_ = imuNow_;
    first_ = false;
    return;
  }
  float d[3];
  for (int i = 0; i < 3; ++i) {
    float tpm = cfg_.ticksPerMeter[i];
    d[i] = std::fabs(tpm) > 1e-6f ? (raw_[i] - last_[i]) / tpm : 0;
    last_[i] = raw_[i];
  }
  float dImu = wrapAngle(imuNow_ - imuLast_);
  imuLast_ = imuNow_;

  float dx = 0, dy = 0, dTh = 0;
  switch (cfg_.type) {
    case LocalizerType::DriveEncoders:
      dx = 0.5f * (d[0] + d[1]);
      dTh = useImu_ ? dImu : (d[1] - d[0]) / std::fmax(cfg_.trackWidth, 0.01f);
      break;
    case LocalizerType::TwoWheelImu:
      dTh = dImu;
      dx = d[0] + cfg_.fwdPodY * dTh;
      dy = d[1] - cfg_.strafePodX * dTh;
      break;
    case LocalizerType::ThreeWheel:
    case LocalizerType::ThreeWheelImu: {
      float span = cfg_.leftPodY - cfg_.rightPodY;
      if (std::fabs(span) < 1e-4f) span = 1e-4f;
      dTh = (cfg_.type == LocalizerType::ThreeWheelImu && useImu_) ? dImu : (d[1] - d[0]) / span;
      dx = 0.5f * ((d[0] + cfg_.leftPodY * dTh) + (d[1] + cfg_.rightPodY * dTh));
      dy = d[2] - cfg_.strafePodX * dTh;
      break;
    }
  }
  Vec2 w = poseExpDelta(dx, dy, dTh, st_.pose.heading);
  st_.pose.x += w.x;
  st_.pose.y += w.y;
  st_.pose.heading = wrapAngle(st_.pose.heading + dTh);

  if (dt > 1e-4f) {
    float a = clampf(cfg_.velFilter, 0.05f, 1.0f);
    st_.vel.vx += a * (w.x / dt - st_.vel.vx);
    st_.vel.vy += a * (w.y / dt - st_.vel.vy);
    st_.vel.w += a * (dTh / dt - st_.vel.w);
  }
  Vec2 r = Vec2(st_.vel.vx, st_.vel.vy).rotated(-st_.pose.heading);
  st_.twist = Twist(r.x, r.y, st_.vel.w);
}

}  // namespace bp
