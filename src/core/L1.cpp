// L1 guidance + braking-limited speed for tank robots. See L1.h.
#include "L1.h"

namespace bp {

void L1Follower::reset() {
  t_ = 0;
  ref_ = Vec2();
  dbg_ = ForesightDebug();
}

// First point ahead on the path that is L1 away from the robot. Walks the
// current segment from the closest point, then the following segments. Past
// the end of the path it continues along the final tangent, so the robot
// keeps aiming straight through the end point instead of turning toward it.
Vec2 L1Follower::findReference(const PathTracker& tr, Vec2 pos, float L1) const {
  const Path& path = tr.path();
  const float step = 0.01f;  // m of arc length per sample
  int budget = 400;
  for (size_t i = tr.index(); i < path.size() && budget > 0; ++i) {
    const Curve& c = path.segment(i).curve;
    float len = std::fmax(c.length(), 1e-4f);
    float comp = (i == tr.index()) ? c.completion(t_) : 0.0f;
    while (budget-- > 0) {
      Vec2 p = c.get(c.parameter(comp));
      if ((p - pos).norm() >= L1) return p;
      if (comp >= 1.0f) break;
      comp = std::fmin(1.0f, comp + step / len);
    }
  }
  // Extend past the end: solve |end + k * tangent - pos| = L1 for k >= 0.
  const Curve& last = path.segment(path.size() - 1).curve;
  Vec2 end = last.end(), tan = last.tangent(1.0f);
  Vec2 rel = end - pos;
  float b = rel.dot(tan), cc = rel.norm2() - L1 * L1;
  float disc = b * b - cc;
  float k = disc > 0 ? -b + std::sqrt(disc) : 0.0f;
  return end + tan * std::fmax(k, 0.0f);
}

DrivePowers L1Follower::calculatePath(PathTracker& tr, const MotionState& s, float deltaTime) {
  (void)deltaTime;
  const ForesightConfig& f = c_->fs;
  if (tr.done()) return {};
  Vec2 pos = s.pose.pos();

  // closest point; move on to the next segment once this one is used up
  for (;;) {
    const Curve& c = tr.current().curve;
    t_ = c.closestParameter(pos, t_);
    if (tr.remaining() > 1 && c.remainingDistance(t_) < 0.01f) {
      tr.advance();
      t_ = 0;
      continue;
    }
    break;
  }
  const PathSegment& seg = tr.current();
  const Curve& curve = seg.curve;
  bool reverse = seg.heading.rule[0].mode == HeadingMode::ReverseTangent;
  float dir = reverse ? -1.0f : 1.0f;
  float speed = s.twist.vx;  // tank: signed forward speed

  // distance left to the end of the whole path (negative once past the end)
  float remaining = curve.remainingDistance(t_);
  for (size_t i = tr.index() + 1; i < tr.path().size(); ++i) remaining += tr.path().segment(i).curve.length();
  if (tr.remaining() == 1 && t_ > 0.999f) remaining = curve.tangent(1.0f).dot(curve.end() - pos);

  bool lastSeg = tr.remaining() == 1;
  if (lastSeg && (remaining < 0.003f || (remaining < 0.02f && std::fabs(speed) < 0.02f))) {
    tr.advance();  // done: the robot switches to holding the end pose
    reset();
    return {};
  }

  // ---- speed: v = min(v_max, sqrt(2 a s)) ----
  float aBrake = f.l1BrakeDecel > 0 ? f.l1BrakeDecel : f.natFwdDecel;
  float vMax = f.maxVel > 0 ? std::fmin(f.maxVel, f.maxFwdVel) : f.maxFwdVel;
  float vCmd = std::fmin(vMax, std::sqrt(2.0f * aBrake * std::fmax(remaining, 0.0f)));
  vCmd = std::fmax(vCmd, f.l1MinSpeed);

  // ---- steering: omega = 2 V sin(eta) / L1 ----
  float L1 = std::fmax(f.l1Distance, 0.02f);
  ref_ = findReference(tr, pos, L1);
  Vec2 travel = (std::fabs(speed) > 0.05f) ? Vec2(s.vel.vx, s.vel.vy).normalized()
                                           : Vec2::polar(dir, s.pose.heading);
  Vec2 r = ref_ - pos;
  float eta = std::atan2(travel.cross(r), travel.dot(r));
  eta = clampf(eta, -kPi / 2, kPi / 2);  // pointing away: turn as hard as allowed
  float V = std::fmax(std::fabs(speed), f.l1MinSpeed);
  float omegaCmd = 2.0f * V * std::sin(eta) / L1;

  // ---- powers: feedforward from the measured kV, plus feedback on the rates ----
  float kV = f.coastKV;
  float fwd = dir * kV * vCmd + f.l1SpeedKP * (dir * vCmd - speed);
  float halfTrack = 0.5f * std::fmax(c_->loc.trackWidth, 0.02f);
  float turn = kV * halfTrack * omegaCmd + f.l1TurnKP * (omegaCmd - s.twist.w);
  // Turning has priority: if both don't fit in the motors, give up forward
  // power, never steering (the same priority Foresight's allocator uses).
  turn = clampf(turn, -1, 1);
  float room = 1.0f - std::fabs(turn);
  DrivePowers out(clampf(fwd, -room, room), 0, turn);

  Pose closest = seg.poseAt(t_);
  dbg_.closest = closest;
  dbg_.translationalError = (pos - closest.pos()).norm();
  dbg_.headingError = wrapAngle(closest.heading - s.pose.heading);
  dbg_.targetVelocity = vCmd;
  dbg_.tangentialSpeed = speed;
  dbg_.remainingDistance = remaining;
  dbg_.completion = curve.completion(t_);
  dbg_.braking = vCmd < std::fabs(speed);
  dbg_.out = out;
  return out;
}

}  // namespace bp
