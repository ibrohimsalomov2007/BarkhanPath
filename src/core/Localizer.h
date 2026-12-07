// Barkhan's Pathing - localizers: drive encoders, two pods + IMU, three pods.
// Pose integration uses the pose exponential like Pedro Pathing 3.
// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing, BSD-3-Clause.
#pragma once
#include "Config.h"
#include "Hal.h"
#include "RPMath.h"

namespace bp {

class Localizer {
 public:
  void configure(const LocalizerConfig& c, IEncoder* e0, IEncoder* e1, IEncoder* e2, IImu* imu, bool imuInverted);
  void apply(const LocalizerConfig& c, bool imuInverted) { cfg_ = c; imuSign_ = imuInverted ? -1.0f : 1.0f; }
  void update(float dt);
  void setPose(const Pose& p);
  const MotionState& state() const { return st_; }
  const Pose& pose() const { return st_.pose; }
  // raw readings for the tuners
  int32_t rawTicks(int i) const { return raw_[i]; }
  float imuHeading() const { return imuNow_; }  // signed (CCW +) and unwrapped
  bool hasImu() const { return imu_ != nullptr && useImu_; }

 private:
  LocalizerConfig cfg_;
  IEncoder* enc_[3] = {nullptr, nullptr, nullptr};
  IImu* imu_ = nullptr;
  bool useImu_ = false;
  float imuSign_ = 1;
  int32_t last_[3] = {0, 0, 0}, raw_[3] = {0, 0, 0};
  float imuLast_ = 0, imuNow_ = 0;
  MotionState st_;
  bool first_ = true;
};

}  // namespace bp
