// Foresight path following, ported from Pedro Pathing 3 (Foresight.java,
// ForesightPowerAllocator.java) to C++ and meters.
// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing, BSD-3-Clause.
#include "Foresight.h"

#include <limits>

namespace bp {

static const float INF = std::numeric_limits<float>::infinity();
static float orNone(float v) { return v > 0 ? v : INF; }

void Foresight::reset() {
  closestT_ = projectedT_ = coastT_ = 0;
  busy_ = true;
  holdTimerStarted_ = false;
  holdTime_ = 0;
  integ_ = 0;
  prevErr_ = 0;
  firstPid_ = true;
  dbg_ = ForesightDebug();
}

float Foresight::headingPid(float err, float dt) {
  float d = 0;
  if (dt > 1e-4f) {
    integ_ += err * dt;
    if (!firstPid_) d = (err - prevErr_) / dt;
  }
  firstPid_ = false;
  prevErr_ = err;
  return c_->headingP * err + c_->headingI * integ_ + c_->headingD * d;
}

Pose Foresight::brakeDisplacement(const Twist& tw, float heading) const {
  float bx = tw.vx * std::fabs(tw.vx) * c_->quadBrakeFwd + tw.vx * c_->linBrakeFwd;
  float by = tw.vy * std::fabs(tw.vy) * c_->quadBrakeStrafe + tw.vy * c_->linBrakeStrafe;
  float hd = tw.w * std::fabs(tw.w) * c_->headBrakeQuad + tw.w * c_->headBrakeLin;
  Vec2 w = poseExpDelta(bx, by, hd, heading);
  return {w.x, w.y, hd};
}

Pose Foresight::coastDisplacement(const Twist& tw, float heading) const {
  float bx = tw.vx * std::fabs(tw.vx) * 0.5f / c_->natFwdDecel;
  float by = tw.vy * std::fabs(tw.vy) * 0.5f / c_->natStrafeDecel;
  float hd = tw.w * std::fabs(tw.w) * c_->headBrakeQuad + tw.w * c_->headBrakeLin;
  Vec2 w = poseExpDelta(bx, by, hd, heading);
  return {w.x, w.y, hd};
}

static Pose plus(const Pose& a, const Pose& b) { return {a.x + b.x, a.y + b.y, a.heading + b.heading}; }

float Foresight::velocityToBrakeInTime(float distance, Vec2 tangent, float heading) const {
  Vec2 t = tangent.rotated(-heading);
  t = {std::fabs(t.x), std::fabs(t.y)};
  float k1 = c_->quadBrakeFwd * t.x * t.x * t.x + c_->quadBrakeStrafe * t.y * t.y * t.y;
  float k2 = c_->linBrakeFwd * t.x * t.x + c_->linBrakeStrafe * t.y * t.y;
  float cc = -std::fabs(distance) / std::fmax(c_->brakeAggression, 1e-3f);
  float v;
  if (std::fabs(k1) < 1e-9f) {
    v = k2 > 1e-9f ? -cc / k2 : INF;
  } else {
    float disc = std::sqrt(std::fmax(k2 * k2 - 4 * k1 * cc, 0.0f));
    float q = -0.5f * (k2 + std::copysign(disc, k2));
    float r1 = q / k1, r2 = std::fabs(q) > 1e-12f ? cc / q : 0;
    v = std::fmax(r1, r2);
  }
  return v * signf(distance == 0 ? 0.0f : distance);
}

float Foresight::coast(float tangentialVel, float deltaTime, float maxAch, const MotionState& s, const Curve& c,
                       float theta, Drivetrain& dt) {
  float maxAccel = orNone(c_->maxAccel), maxVel = orNone(c_->maxVel), maxDecel = orNone(c_->maxDecel);
  float maxPathSpeed = orNone(c_->maxPathSpeed), decelScale = orNone(c_->maxDecelScale);
  float cdv = c_->coastDownToVelocity;
  if (decelScale != INF) {
    float nd = dt.interpolateAcceleration(c_->natFwdDecel, c_->natStrafeDecel, theta);
    maxDecel = std::fmin(decelScale * nd, maxDecel);
  }
  float targetVel = maxAch;
  if (maxPathSpeed != INF) targetVel = std::fmin(targetVel, maxPathSpeed * maxAch);
  if (maxVel != INF) targetVel = std::fmin(targetVel, maxVel);
  if (maxAccel != INF) targetVel = std::fmin(targetVel, tangentialVel + maxAccel * deltaTime);
  float ff = targetVel;
  if (maxDecel != INF) {
    Pose projected = plus(s.pose, coastDisplacement(s.twist, s.pose.heading));
    coastT_ = c.closestParameter(projected.pos(), coastT_);
    Vec2 pt = c.tangent(coastT_);
    float rem = c.remainingDistance(coastT_);
    if (rem <= 0.00025f) rem = pt.dot(c.get(coastT_) - projected.pos());
    float discrim = cdv * cdv + 2 * maxDecel * rem;
    float nd = dt.interpolateAcceleration(c_->natFwdDecel, c_->natStrafeDecel, theta);
    float ex2 = -2 * nd * rem;
    float excess = signf(ex2) * std::sqrt(std::fabs(ex2));
    float momentumCannot = std::fmax(0.0f, cdv - excess);
    float needed = std::sqrt(std::fabs(discrim)) * signf(discrim);
    targetVel = std::fmin(targetVel, needed);
    ff = std::fmin(ff, momentumCannot);
  }
  if (targetVel >= maxAch) {
    targetVelocity_ = maxAch;
    return 1.0f;
  }
  targetVelocity_ = targetVel;
  return std::fmax(c_->coastKV * ff, 0.0f);
}

float Foresight::drive(bool braking, float profiled, float deltaTime, float angleToTangent, float tangentialVel,
                       const MotionState& s, const Curve& c, Drivetrain& dt) {
  float maxAch = dt.interpolateVelocity(c_->maxFwdVel, c_->maxStrafeVel, angleToTangent);
  targetVelocity_ = std::fmin(profiled, maxAch);
  if (!braking) return coast(tangentialVel, deltaTime, maxAch, s, c, angleToTangent, dt);
  return c_->brakeKV * targetVelocity_;
}

float Foresight::translational(const Pose& cur, Vec2 target, Vec2 normal, Vec2& out) const {
  Vec2 disp = (target - cur.pos()).projectOnto(normal);
  float err = disp.norm();
  out = Vec2(0, 0);
  if (err < c_->minCorrectionDist) return 0;
  Vec2 body = disp.rotated(-cur.heading);
  Vec2 v(twoLevel(c_->fwdTransPrimary, c_->fwdTransSecondary, body.x),
         twoLevel(c_->strafeTransPrimary, c_->strafeTransSecondary, body.y));
  out = v.projectOnto(body).rotated(cur.heading);
  return err;
}

static float clampBraking(float power, float motion, float maxBraking) {
  if (motion * power >= 0) return power;
  return std::copysign(std::fmin(std::fabs(power), maxBraking), power);
}

DrivePowers Foresight::toRobot(Vec2 field, const MotionState& s, float heading) const {
  Vec2 r = field.rotated(-s.pose.heading);
  return {clampBraking(r.x, s.twist.vx, c_->maxBrakingPower), clampBraking(r.y, s.twist.vy, c_->maxBrakingPower),
          heading};
}

float Foresight::scaling(Drivetrain& dt, Vec2 cur, float curH, Vec2 dv, float dh, const MotionState& s) const {
  return dt.maxScaling(toRobot(cur, s, curH), toRobot(dv, s, dh));
}

DrivePowers Foresight::allocate(Drivetrain& dt, const MotionState& s, float headingFF, Vec2 transVec, Vec2 driveVec,
                                float headingPower, float transErr, float headErr) {
  bool transPriority = std::fabs(transErr) > c_->translationalDeviationTol;
  bool headPriority = std::fabs(headErr) > c_->headingDeviationTol;
  headingFF += headingPower * c_->headingDriveRatio;
  headingPower *= (1 - c_->headingDriveRatio);
  struct Item { bool angular; Vec2 v; float h; };
  Item items[4];
  Item hFF{true, {}, headingFF}, tr{false, transVec, 0}, hP{true, {}, headingPower}, dr{false, driveVec, 0};
  if (transPriority && headPriority) { items[0] = hFF; items[1] = tr; items[2] = hP; items[3] = dr; }
  else if (headPriority) { items[0] = hFF; items[1] = hP; items[2] = tr; items[3] = dr; }
  else { items[0] = hFF; items[1] = tr; items[2] = dr; items[3] = hP; }
  Vec2 pathing(0, 0);
  float heading = 0;
  for (auto& it : items) {
    if (it.angular) {
      float k = scaling(dt, pathing, heading, Vec2(0, 0), it.h, s);
      heading += k * it.h;
    } else {
      float k = scaling(dt, pathing, heading, it.v, 0, s);
      pathing = pathing + it.v * k;
    }
  }
  return toRobot(pathing, s, heading);
}

DrivePowers Foresight::calculatePath(Drivetrain& dt, PathTracker& tr, const MotionState& s, float deltaTime) {
  if (!dt.holonomic()) return calculatePathTank(dt, tr, s, deltaTime);
  if (tr.done()) return {};
  const PathSegment& seg = tr.current();
  const Curve& curve = seg.curve;
  closestT_ = curve.closestParameter(s.pose.pos(), closestT_);

  if (atParametricEnd()) {
    closestT_ = 1.0f;
    dbg_.closest = seg.poseAt(1.0f);
    tr.advance();
    if (!tr.done()) {
      reset();
      return calculatePath(dt, tr, s, deltaTime);
    }
    reset();
    return {};
  }
  float targetHeading = seg.headingAt(closestT_);
  Pose closest = seg.poseAt(closestT_);
  Vec2 closestTangent = curve.tangent(closestT_);
  float tangentialSpeed = Vec2(s.vel.vx, s.vel.vy).dot(closestTangent);

  Pose projected = plus(s.pose, brakeDisplacement(s.twist, s.pose.heading));
  projectedT_ = curve.closestParameter(projected.pos(), projectedT_);
  float projTargetHeading = seg.headingAt(projectedT_);
  Vec2 projTangent = curve.tangent(projectedT_);
  Vec2 projTarget = curve.get(projectedT_);
  Vec2 projNormal = curve.leftNormal(projectedT_);
  float projRemaining = curve.remainingDistance(projectedT_);
  if (projRemaining <= 0.00025f) projRemaining = projTangent.dot(projTarget - projected.pos());
  float angleToTangent = projTangent.angle() - projected.heading;

  float velToBrake = velocityToBrakeInTime(projRemaining, projTangent, projected.heading);
  bool braking = velToBrake <= 0 || projRemaining <= 0;
  if (braking && tr.remaining() > 1 && c_->pathSkip) {
    tr.advance();
    reset();
    return calculatePath(dt, tr, s, deltaTime);
  }

  float headingError = wrapAngle(projTargetHeading - projected.heading);
  float currentHeadingError = wrapAngle(targetHeading - s.pose.heading);
  float total = headingPid(headingError, deltaTime);
  float feedback = c_->headingP * currentHeadingError + c_->headingI * integ_;
  float ff;
  if (std::fabs(total) <= 1e-3f) { feedback = 0; ff = 0; }
  else if (total * feedback < 0) { ff = total; feedback = 0; }
  else if (std::fabs(feedback) >= std::fabs(total)) { ff = 0; feedback = total; }
  else ff = total - feedback;
  ff += c_->headingKS * signf(headingError);

  Vec2 driveVec = projTangent * drive(braking && c_->brakeAtEnd, velToBrake, deltaTime, angleToTangent,
                                      tangentialSpeed, s, curve, dt);
  Vec2 transVec;
  float transErr = translational(projected, projTarget, projNormal, transVec);

  if (c_->cosineScale) {
    auto cosScale = [](float e, float r) { return std::cos(std::fmin(std::fabs(e) * (kPi / 2) / r, kPi / 2)); };
    bool atStart = projectedT_ <= c_->parametricT;
    if (atStart) {
      Vec2 toStart = curve.start() - projected.pos();
      float tangentDisp = toStart.dot(closestTangent);
      if (tangentDisp > 0.0254f && transErr > c_->translationalDeviationTol) driveVec = driveVec * (tangentDisp / transErr);
      if (std::fabs(headingError) > c_->headingDeviationTol) driveVec = driveVec * cosScale(headingError, c_->headingDeviationTol);
    } else if (std::fabs(headingError) > 2 * c_->headingDeviationTol || transErr > 2 * c_->translationalDeviationTol) {
      driveVec = driveVec * (cosScale(transErr, c_->translationalDeviationTol) * cosScale(headingError, c_->headingDeviationTol));
    }
  }

  DrivePowers out = allocate(dt, s, ff, transVec, driveVec, feedback, transErr, headingError);
  dbg_.closest = closest;
  dbg_.translationalError = (s.pose.pos() - closest.pos()).norm();
  dbg_.headingError = currentHeadingError;
  dbg_.targetVelocity = targetVelocity_;
  dbg_.tangentialSpeed = tangentialSpeed;
  dbg_.remainingDistance = curve.remainingDistance(closestT_);
  dbg_.completion = curve.completion(closestT_);
  dbg_.braking = braking && c_->brakeAtEnd;
  dbg_.out = out;
  return out;
}

bool Foresight::holdDone(float transErr, float headErr, float speed) {
  bool timeout = holdTime_ * 1000.0f > c_->timeoutMs;
  return (busy_ && timeout) || (std::fabs(headErr) < c_->headingConstraint && transErr < c_->translationalConstraint &&
                                std::fabs(speed) < c_->velocityConstraint);
}

DrivePowers Foresight::calculateHold(Drivetrain& dt, const Pose& target, const MotionState& s, bool useScaling,
                                     float deltaTime) {
  if (!dt.holonomic()) return calculateHoldTank(dt, target, s, deltaTime);
  closestT_ = 1.0f;
  if (!holdTimerStarted_) { holdTimerStarted_ = true; holdTime_ = 0; }
  else holdTime_ += deltaTime;

  Pose projected = plus(s.pose, brakeDisplacement(s.twist, s.pose.heading));
  float headingCorrection = headingPid(wrapAngle(target.heading - projected.heading), deltaTime) +
                            c_->headingKS * signf(wrapAngle(target.heading - projected.heading));
  float headingError = wrapAngle(target.heading - s.pose.heading);
  Vec2 disp = target.pos() - projected.pos();
  float dist = disp.norm();
  float transErr = target.distance(s.pose);
  Vec2 transVec(0, 0);
  float tangentialSpeed = 0;
  if (dist >= 1e-4f) {
    Vec2 tangent = disp / dist;
    tangentialSpeed = tangent.dot(Vec2(s.vel.vx, s.vel.vy));
    translational(projected, target.pos(), tangent, transVec);
  }
  if (holdDone(transErr, headingError, tangentialSpeed)) busy_ = false;
  if (useScaling) {
    transVec = transVec * c_->holdTransScale;
    headingCorrection *= c_->holdHeadScale;
  }
  DrivePowers out = toRobot(transVec, s, headingCorrection);
  dbg_.closest = target;
  dbg_.translationalError = transErr;
  dbg_.headingError = headingError;
  dbg_.targetVelocity = 0;
  dbg_.braking = false;
  dbg_.out = out;
  return out;
}

// ------------------------------------------------------------------ tank
// Pedro has no tank support. Same speed planning (coast/brake with the measured
// braking model), but sideways error is corrected by turning toward the path.

DrivePowers Foresight::calculatePathTank(Drivetrain& dt, PathTracker& tr, const MotionState& s, float deltaTime) {
  if (tr.done()) return {};
  const PathSegment& seg = tr.current();
  const Curve& curve = seg.curve;
  bool reverse = seg.heading.rule[0].mode == HeadingMode::ReverseTangent;
  closestT_ = curve.closestParameter(s.pose.pos(), closestT_);
  if (atParametricEnd()) {
    closestT_ = 1.0f;
    tr.advance();
    reset();
    if (!tr.done()) return calculatePathTank(dt, tr, s, deltaTime);
    return {};
  }
  Vec2 closestTangent = curve.tangent(closestT_);
  Pose closest = seg.poseAt(closestT_);
  float tangentialSpeed = Vec2(s.vel.vx, s.vel.vy).dot(closestTangent);

  Pose projected = plus(s.pose, brakeDisplacement(s.twist, s.pose.heading));
  projectedT_ = curve.closestParameter(projected.pos(), projectedT_);
  Vec2 projTangent = curve.tangent(projectedT_);
  Vec2 projTarget = curve.get(projectedT_);
  Vec2 projNormal = curve.leftNormal(projectedT_);
  float projRemaining = curve.remainingDistance(projectedT_);
  if (projRemaining <= 0.00025f) projRemaining = projTangent.dot(projTarget - projected.pos());
  float angleToTangent = projTangent.angle() - projected.heading;
  float velToBrake = velocityToBrakeInTime(projRemaining, projTangent, projected.heading);
  bool braking = velToBrake <= 0 || projRemaining <= 0;
  if (braking && tr.remaining() > 1 && c_->pathSkip) {
    tr.advance();
    reset();
    return calculatePathTank(dt, tr, s, deltaTime);
  }
  float flip = reverse ? kPi : 0.0f;
  float lateral = (projTarget - projected.pos()).dot(projNormal);
  float steer = std::atan(c_->tankSteerGain * lateral);
  float steerMax = kPi / 3;
  steer = clampf(steer, -steerMax, steerMax);
  float projTargetHeading = projTangent.angle() + steer + flip;
  float headingError = wrapAngle(projTargetHeading - projected.heading);
  float curLateral = (closest.pos() - s.pose.pos()).dot(curve.leftNormal(closestT_));
  float curTarget = closestTangent.angle() + clampf(std::atan(c_->tankSteerGain * curLateral), -steerMax, steerMax) + flip;
  float currentHeadingError = wrapAngle(curTarget - s.pose.heading);

  float total = headingPid(headingError, deltaTime);
  float feedback = c_->headingP * currentHeadingError + c_->headingI * integ_;
  float ff;
  if (std::fabs(total) <= 1e-3f) { feedback = 0; ff = 0; }
  else if (total * feedback < 0) { ff = total; feedback = 0; }
  else if (std::fabs(feedback) >= std::fabs(total)) { ff = 0; feedback = total; }
  else ff = total - feedback;
  ff += c_->headingKS * signf(headingError);

  Vec2 driveVec = projTangent * drive(braking && c_->brakeAtEnd, velToBrake, deltaTime, angleToTangent,
                                      tangentialSpeed, s, curve, dt);
  float transErr = std::fabs(lateral);
  DrivePowers out = allocate(dt, s, ff, Vec2(0, 0), driveVec, feedback, transErr, headingError);
  dbg_.closest = closest;
  dbg_.translationalError = (s.pose.pos() - closest.pos()).norm();
  dbg_.headingError = currentHeadingError;
  dbg_.targetVelocity = targetVelocity_;
  dbg_.tangentialSpeed = tangentialSpeed;
  dbg_.remainingDistance = curve.remainingDistance(closestT_);
  dbg_.completion = curve.completion(closestT_);
  dbg_.braking = braking && c_->brakeAtEnd;
  dbg_.out = out;
  return out;
}

DrivePowers Foresight::calculateHoldTank(Drivetrain& dt, const Pose& target, const MotionState& s, float deltaTime) {
  (void)dt;
  closestT_ = 1.0f;
  if (!holdTimerStarted_) { holdTimerStarted_ = true; holdTime_ = 0; }
  else holdTime_ += deltaTime;
  Pose projected = plus(s.pose, brakeDisplacement(s.twist, s.pose.heading));
  Vec2 d = target.pos() - projected.pos();
  float dist = d.norm();
  float transErr = target.distance(s.pose);
  float desired = target.heading;
  float along = d.dot(Vec2::polar(1, projected.heading));
  float near = std::fmax(0.03f, 10 * c_->translationalConstraint);
  float fwd = twoLevel(c_->fwdTransPrimary, c_->fwdTransSecondary, along);  // near: fix the error along the heading
  if (dist > near) {  // far: turn toward the point and drive to it
    float bearing = d.angle();
    bool back = std::fabs(wrapAngle(bearing - projected.heading)) > kPi / 2;
    desired = bearing + (back ? kPi : 0);
    fwd *= std::fmax(0.0f, std::cos(wrapAngle(desired - projected.heading)));
  }
  float herr = wrapAngle(desired - projected.heading);
  float turn = headingPid(herr, deltaTime) + c_->headingKS * signf(herr);
  float headingError = wrapAngle(target.heading - s.pose.heading);
  if (holdDone(transErr, headingError, std::fabs(s.twist.vx))) busy_ = false;
  DrivePowers out(clampBraking(fwd, s.twist.vx, c_->maxBrakingPower), 0, turn);
  dbg_.closest = target;
  dbg_.translationalError = transErr;
  dbg_.headingError = headingError;
  dbg_.out = out;
  return out;
}

}  // namespace bp
