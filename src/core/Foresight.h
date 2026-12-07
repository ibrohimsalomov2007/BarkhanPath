// Barkhan's Pathing - Foresight path following, ported from Pedro Pathing 3.
// The robot predicts where it would stop if it braked now (from its velocity
// and measured braking coefficients), steers that predicted pose onto the
// path, and coasts or brakes so it stops exactly at the end.
//
// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing,
// BSD-3-Clause (see LICENSE-PEDRO in the library folder).
#pragma once
#include "Config.h"
#include "Drivetrain.h"
#include "Path.h"

namespace bp {

class PathTracker {
 public:
  void start(const Path& p) { path_ = p; idx_ = 0; }
  bool done() const { return idx_ >= path_.size(); }
  const PathSegment& current() const { return path_.segment(idx_); }
  void advance() { if (idx_ < path_.size()) ++idx_; }
  size_t remaining() const { return path_.size() - idx_; }
  size_t index() const { return idx_; }
  Pose endPose() const { return path_.endPose(); }
  const Path& path() const { return path_; }

 private:
  Path path_;
  size_t idx_ = 0;
};

struct ForesightDebug {
  Pose closest;
  float translationalError = 0, headingError = 0, targetVelocity = 0, tangentialSpeed = 0;
  float remainingDistance = 0, completion = 0;
  bool braking = false;
  DrivePowers out;
};

class Foresight {
 public:
  void setConfig(const ForesightConfig* c) { c_ = c; }
  void reset();
  DrivePowers calculatePath(Drivetrain& dt, PathTracker& tr, const MotionState& s, float deltaTime);
  DrivePowers calculateHold(Drivetrain& dt, const Pose& target, const MotionState& s, bool useScaling,
                            float deltaTime);
  bool isBusy() const { return busy_; }
  bool atParametricEnd() const { return closestT_ >= 1.0f - c_->parametricT; }
  const ForesightDebug& debug() const { return dbg_; }

  // also used by the tuners
  Pose brakeDisplacement(const Twist& tw, float heading) const;
  float velocityToBrakeInTime(float distance, Vec2 tangent, float heading) const;

 private:
  DrivePowers calculatePathTank(Drivetrain& dt, PathTracker& tr, const MotionState& s, float deltaTime);
  DrivePowers calculateHoldTank(Drivetrain& dt, const Pose& target, const MotionState& s, float deltaTime);
  Pose coastDisplacement(const Twist& tw, float heading) const;
  float drive(bool braking, float profiled, float deltaTime, float angleToTangent, float tangentialVel,
              const MotionState& s, const Curve& c, Drivetrain& dt);
  float coast(float tangentialVel, float deltaTime, float maxAchievable, const MotionState& s, const Curve& c,
              float theta, Drivetrain& dt);
  float translational(const Pose& cur, Vec2 target, Vec2 normal, Vec2& out) const;
  float headingPid(float err, float deltaTime);
  float twoLevel(float primary, float secondary, float e) const {
    return (std::fabs(e) >= c_->transThreshold ? primary : secondary) * e;
  }
  DrivePowers allocate(Drivetrain& dt, const MotionState& s, float headingFF, Vec2 translationalVec,
                       Vec2 driveVec, float headingPower, float translationalError, float headingError);
  DrivePowers toRobot(Vec2 field, const MotionState& s, float heading) const;
  float scaling(Drivetrain& dt, Vec2 cur, float curH, Vec2 dv, float dh, const MotionState& s) const;
  bool holdDone(float transErr, float headErr, float speed);

  const ForesightConfig* c_ = nullptr;
  float closestT_ = 0, projectedT_ = 0, coastT_ = 0;
  float targetVelocity_ = 0;
  bool busy_ = false;
  float holdTime_ = 0;
  bool holdTimerStarted_ = false;
  float integ_ = 0, prevErr_ = 0;
  bool firstPid_ = true;
  ForesightDebug dbg_;
};

}  // namespace bp
