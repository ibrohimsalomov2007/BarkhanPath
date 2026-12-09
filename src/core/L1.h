// Barkhan's Pathing - L1 path following for tank (differential) robots.
//
// Steering: nonlinear L1 guidance (Park, Deyst & How, AIAA GNC 2004). Pick the
// point on the path a distance L1 ahead of the robot, measure the angle eta
// between the direction of travel and the line to that point, and turn at
//     omega = 2 * V * sin(eta) / L1
// which is exactly the rate needed to drive the circle through both points.
// Near a straight path this acts like a PD controller with damping 0.707 and
// natural frequency sqrt(2) * V / L1, so L1 is the only steering setting.
//
// Speed: braking-limited profile
//     v = min(v_max, sqrt(2 * a_brake * distance_left))
// i.e. full speed until braking at a_brake would stop the robot at the end.
#pragma once
#include "Config.h"
#include "Drivetrain.h"
#include "Foresight.h"
#include "Path.h"

namespace bp {

class L1Follower {
 public:
  void setConfig(const Config* c) { c_ = c; }
  void reset();
  // Returns zero powers and advances the tracker past the last segment when done.
  DrivePowers calculatePath(PathTracker& tr, const MotionState& s, float deltaTime);
  const ForesightDebug& debug() const { return dbg_; }
  Vec2 referencePoint() const { return ref_; }

 private:
  Vec2 findReference(const PathTracker& tr, Vec2 pos, float L1) const;
  const Config* c_ = nullptr;
  float t_ = 0;  // closest parameter on the current segment
  Vec2 ref_;
  ForesightDebug dbg_;
};

}  // namespace bp
