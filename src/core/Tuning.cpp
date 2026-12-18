// Barkhan's Pathing - auto-tune steps and tests, ported from the Pedro Pathing 3
// Quickstart tuners (ForesightTuner, localizer tuners, Tests) as non-blocking
// state machines, in meters.
// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing, BSD-3-Clause.
#include <cstdio>
#include <deque>

#include "Robot.h"

namespace bp {

// ------------------------------------------------------------------ helpers

static float param(const Params& p, const char* k, float def) {
  auto it = p.find(k);
  return it == p.end() ? def : it->second;
}

static std::vector<float> biasedGradient(int count, float mx, float mn, float bias) {
  std::vector<float> v;
  if (count < 2) { v.push_back(mx); return v; }
  for (int i = 0; i < count; ++i) {
    float t = (float)i / (count - 1);
    v.push_back(mn + (1 - std::pow(t, bias)) * (mx - mn));
  }
  return v;
}

// d = linear * v + quadratic * v^2 (no intercept), least squares
static bool quadraticFit(const std::vector<std::pair<float, float>>& s, float& lin, float& quad) {
  double s11 = 0, s12 = 0, s22 = 0, t1 = 0, t2 = 0;
  for (auto& p : s) {
    double x1 = p.first, d = p.second, x2 = x1 * x1;
    s11 += x1 * x1; s12 += x1 * x2; s22 += x2 * x2; t1 += x1 * d; t2 += x2 * d;
  }
  double det = s11 * s22 - s12 * s12;
  if (std::fabs(det) < 1e-12) return false;
  lin = (float)((t1 * s22 - t2 * s12) / det);
  quad = (float)((s11 * t2 - s12 * t1) / det);
  return std::isfinite(lin) && std::isfinite(quad);
}

// First-order system identification from a constant-power step (Pedro's method):
// steady gain K from the last samples, time constant tau from log(K - v).
static bool systemId(const std::vector<std::pair<float, float>>& tv, float power, float& K, float& tau) {
  int n = (int)tv.size();
  if (n < 6) return false;
  int samples = n < 15 ? n / 2 : 15;
  double sum = 0;
  for (int i = n - samples; i < n; ++i) sum += tv[i].second;
  K = (float)(sum / samples / power);
  if (!(K > 0)) return false;
  double sx = 0, sy = 0, sxy = 0, sxx = 0;
  int m = 0;
  for (auto& p : tv) {
    float vel = p.second / power;
    if (vel > 0.8f * K || vel < 0.1f * K) continue;
    double y = std::log(K - vel), x = p.first;
    sx += x; sy += y; sxy += x * y; sxx += x * x;
    ++m;
  }
  if (m < 2) return false;
  double slope = (m * sxy - sx * sy) / (m * sxx - sx * sx);
  if (!std::isfinite(slope) || slope >= 0) return false;
  tau = (float)(-1.0 / slope);
  return true;
}

static void fail(Step& s, const char* msg) {
  s.result.ok = false;
  s.result.message = msg;
}

static DrivePowers axisPower(int axis, float p, float turn = 0) {
  return axis == 0 ? DrivePowers(p, 0, turn) : DrivePowers(0, p, turn);
}
static float axisOf(const Pose& p, int axis) { return axis == 0 ? p.x : p.y; }
static float axisVel(const Twist& t, int axis) { return axis == 0 ? t.vx : t.vy; }

// ------------------------------------------------------------------ localizer tuners (push / spin by hand)
// kind 0: push forward `amount` m | 1: push left `amount` m | 2: spin CCW `amount` degrees (IMU used if present)
// Results are config keys, ready to apply.
class LocStep : public Step {
 public:
  LocStep(int kind, float amount) : kind_(kind), amount_(amount) {}
  void start(Robot& r) override {
    for (int i = 0; i < 3; ++i) t0_[i] = r.localizer().rawTicks(i);
    lastImu_ = r.localizer().imuHeading();
    r.drivetrain().stop(false);  // coast so the robot can be pushed
  }
  bool update(Robot& r, float) override {
    r.drivetrain().stop(false);
    float h = r.localizer().imuHeading();
    imu_ += wrapAngle(h - lastImu_);
    lastImu_ = h;
    long d[3];
    for (int i = 0; i < 3; ++i) d[i] = (long)(r.localizer().rawTicks(i) - t0_[i]);
    char b[96];
    snprintf(b, sizeof b, "ticks %ld / %ld / %ld   IMU %.1f deg", d[0], d[1], d[2], rad2deg(imu_));
    status = b;
    if (!stopRequested) return false;
    compute(r, d);
    return true;
  }

 private:
  void put(const char* k, float v) { result.values.push_back({k, v}); }
  void compute(Robot& r, const long d[3]) {
    const Config& c = r.config();
    LocalizerType t = c.loc.type;
    bool three = t == LocalizerType::ThreeWheel || t == LocalizerType::ThreeWheelImu;
    if (kind_ == 0 || kind_ == 1) {
      if (amount_ <= 0) { fail(*this, "Enter the distance you pushed"); return; }
      auto tpm = [&](int i, const char* k) {
        if (d[i] == 0) { fail(*this, "An encoder did not count: check its wiring and pins"); return; }
        put(k, d[i] / amount_);
      };
      if (kind_ == 0) {
        tpm(0, "tpm0");
        if (t == LocalizerType::DriveEncoders || three) tpm(1, "tpm1");
      } else {
        if (t == LocalizerType::DriveEncoders) { fail(*this, "Tank drive has no strafe encoder"); return; }
        tpm(three ? 2 : 1, three ? "tpm2" : "tpm1");
      }
      return;
    }
    // spin
    float dist[3];
    for (int i = 0; i < 3; ++i) dist[i] = std::fabs(c.loc.ticksPerMeter[i]) > 1e-6f ? d[i] / c.loc.ticksPerMeter[i] : 0;
    bool imu = r.localizer().hasImu();
    float theta = deg2rad(amount_);
    if (imu) {
      if (std::fabs(imu_) < 0.5f) { fail(*this, "The IMU barely moved: check it, or spin further"); return; }
      put("imuInverted", (c.imu.inverted != (imu_ < 0)) ? 1.0f : 0.0f);
      // the IMU reading is relative to its current inverted setting
      theta = std::fabs(imu_);
    }
    if (theta < 0.5f) { fail(*this, "Spin at least 90 degrees"); return; }
    switch (t) {
      case LocalizerType::DriveEncoders:
        put("trackWidth", (dist[1] - dist[0]) / theta);  // also used by the L1 follower
        break;
      case LocalizerType::TwoWheelImu:
        if (!imu) { fail(*this, "Two-wheel localizer needs a working IMU"); return; }
        put("fwdPodY", -dist[0] / theta);
        put("strafePodX", dist[1] / theta);
        break;
      default:
        put("leftPodY", -dist[0] / theta);
        put("rightPodY", -dist[1] / theta);
        put("strafePodX", dist[2] / theta);
        break;
    }
  }
  int kind_;
  float amount_;
  int32_t t0_[3] = {0, 0, 0};
  float imu_ = 0, lastImu_ = 0;
};

// ------------------------------------------------------------------ Foresight tuner steps

class VelocityStep : public Step {  // Max Forward / Strafe Velocity
 public:
  VelocityStep(int axis, float dist) : axis_(axis), dist_(dist) {}
  void start(Robot& r) override { r.setPose(Pose()); }
  bool update(Robot& r, float dt) override {
    if (axis_ == 1 && !r.drivetrain().holonomic()) { fail(*this, "Tank drive can't strafe"); return true; }
    time_ += dt;
    if (stopRequested) { fail(*this, "Stopped"); return true; }
    const MotionState& s = r.state();
    if (std::fabs(axisOf(s.pose, axis_)) > dist_ || time_ > 8.0f) {
      r.drivetrain().stop(true);
      if (time_ > 8.0f) { fail(*this, "Did not reach the distance in 8 s"); return true; }
      float avg = 0;
      for (float v : ring_) avg += v;
      avg = ring_.empty() ? 0 : avg / ring_.size();
      if (avg <= 0) fail(*this, "Measured zero velocity: check the localizer");
      result.values.push_back({"velocity", avg});
      return true;
    }
    r.drivetrain().drive(axisPower(axis_, 1.0f), true);
    ring_.push_back(std::fabs(axisVel(s.twist, axis_)));
    if (ring_.size() > 10) ring_.pop_front();
    char b[64];
    snprintf(b, sizeof b, "%.2f m of %.2f m, %.2f m/s", std::fabs(axisOf(s.pose, axis_)), dist_, ring_.back());
    status = b;
    return false;
  }

 private:
  int axis_;
  float dist_, time_ = 0;
  std::deque<float> ring_;
};

class DecelStep : public Step {  // Forward / Strafe Deceleration
 public:
  DecelStep(int axis, float vel) : axis_(axis), vel_(vel) {}
  void start(Robot& r) override { r.setPose(Pose()); }
  bool update(Robot& r, float dt) override {
    if (axis_ == 1 && !r.drivetrain().holonomic()) { fail(*this, "Tank drive can't strafe"); return true; }
    if (stopRequested) { fail(*this, "Stopped"); return true; }
    time_ += dt;
    float v = axisVel(r.state().twist, axis_);
    if (!stopping_) {
      if (std::fabs(v) > vel_) {
        stopping_ = true;
        v0_ = std::fabs(v);
        time_ = 0;
        r.drivetrain().stop(false);  // coast: natural deceleration
      } else {
        if (time_ > 5.0f) { r.drivetrain().stop(true); fail(*this, "Never reached the test velocity: lower it"); return true; }
        r.drivetrain().drive(axisPower(axis_, 1.0f), false);
      }
      status = "speeding up";
      return false;
    }
    r.drivetrain().stop(false);
    status = "coasting to a stop";
    if (std::fabs(v) <= 0.025f || time_ > 5.0f) {
      float decel = time_ > 0 ? (v0_ - std::fabs(v)) / time_ : 0;
      if (!(decel > 0)) fail(*this, "Could not measure deceleration");
      result.values.push_back({"decel", std::fabs(decel)});
      return true;
    }
    return false;
  }

 private:
  int axis_;
  float vel_, time_ = 0, v0_ = 0;
  bool stopping_ = false;
};

class HeadingBrakingStep : public Step {
 public:
  void start(Robot& r) override {
    r.setPose(Pose());
    powers_ = biasedGradient(12, 1.0f, 0.2f, 1.5f);
    prevH_ = r.pose().heading;
  }
  bool update(Robot& r, float dt) override {
    if (stopRequested) { fail(*this, "Stopped"); return true; }
    float h = r.pose().heading;
    total_ += wrapAngle(h - prevH_);
    prevH_ = h;
    timer_ += dt;
    int dir = (iter_ % 2 == 0) ? 1 : -1;
    float power = powers_[iter_ < (int)powers_.size() ? iter_ : powers_.size() - 1];
    float w = r.state().vel.w;
    if (!braking_) {
      if (timer_ > 2.0f) {
        start_ = total_;
        measured_ = std::fabs(w);
        braking_ = true;
        timer_ = 0;
        r.drivetrain().drive(DrivePowers(0, 0, -0.001f * dir), true);
      } else {
        r.drivetrain().drive(DrivePowers(0, 0, power * dir), false);
      }
    } else {
      if (std::fabs(w) > 0.02f && timer_ < 3.0f) {
        r.drivetrain().drive(DrivePowers(0, 0, -0.001f * dir), true);
      } else {
        data_.push_back({measured_, std::fabs(total_ - start_)});
        ++iter_;
        braking_ = false;
        timer_ = 0;
        if (iter_ >= (int)powers_.size()) {
          float lin, quad;
          if (!quadraticFit(data_, lin, quad)) { fail(*this, "Fit failed"); return true; }
          result.values.push_back({"linear", lin});
          result.values.push_back({"quadratic", quad});
          return true;
        }
      }
    }
    char b[48];
    snprintf(b, sizeof b, "trial %d of %d", iter_ + 1, (int)powers_.size());
    status = b;
    return false;
  }

 private:
  std::vector<float> powers_;
  std::vector<std::pair<float, float>> data_;
  int iter_ = 0;
  bool braking_ = false;
  float timer_ = 0, total_ = 0, prevH_ = 0, start_ = 0, measured_ = 0;
};

// Heading Tuner / Forward & Strafe Translational: constant-power step + system identification
class SysIdStep : public Step {
 public:
  SysIdStep(int axis) : axis_(axis) {}  // 0 forward, 1 strafe, 2 heading
  void start(Robot& r) override { r.setPose(Pose()); }
  bool update(Robot& r, float dt) override {
    if (axis_ == 1 && !r.drivetrain().holonomic()) { fail(*this, "Tank drive can't strafe"); return true; }
    if (stopRequested) { fail(*this, "Stopped"); return true; }
    const float P = 0.4f, RUN = 1.2f;
    time_ += dt;
    const MotionState& s = r.state();
    float v = axis_ == 2 ? std::fabs(s.vel.w) : std::fabs(axisVel(s.twist, axis_));
    samples_.push_back({time_, v});
    if (time_ < RUN) {
      r.drivetrain().drive(axis_ == 2 ? DrivePowers(0, 0, P) : axisPower(axis_, P), false);
      status = "measuring response";
      return false;
    }
    r.drivetrain().stop(false);
    float K, tau;
    if (!systemId(samples_, P, K, tau)) { fail(*this, "Failed calibration: not enough samples while speeding up"); return true; }
    auto kP = [&](float alpha) { return tau * alpha * alpha / K; };
    if (axis_ == 2) {
      result.values.push_back({"kP", kP(18.25f)});
    } else {
      result.values.push_back({"primary", kP(10.2f)});
      result.values.push_back({"secondary", kP(6.2f)});
      if (axis_ == 0) {
        result.values.push_back({"coastKV", 1.0f / K});
        result.values.push_back({"brakeKV", 0.85f / K});
      }
    }
    return true;
  }

 private:
  int axis_;
  float time_ = 0;
  std::vector<std::pair<float, float>> samples_;
};

class BrakingStep : public Step {  // Forward / Strafe Braking
 public:
  BrakingStep(int axis, float dist, float hLin, float hQuad, float hKP)
      : axis_(axis), dist_(std::fmax(dist, 0.381f)), hLin_(hLin), hQuad_(hQuad), hKP_(hKP) {}
  void start(Robot& r) override {
    r.setPose(Pose());
    powers_ = biasedGradient(5, 0.7f, 0.3f, 1.5f);
  }
  float headingPower(Robot& r) {
    float w = r.state().vel.w;
    float brakeDist = hLin_ * w + hQuad_ * w * std::fabs(w);
    float err = wrapAngle(-r.pose().heading) - brakeDist;
    return clampf(hKP_ * err, -0.3f, 1.0f) / 2;
  }
  bool update(Robot& r, float dt) override {
    if (axis_ == 1 && !r.drivetrain().holonomic()) { fail(*this, "Tank drive can't strafe"); return true; }
    if (stopRequested) { fail(*this, "Stopped"); return true; }
    timer_ += dt;
    const Pose& p = r.pose();
    float along = axisOf(p, axis_), across = axisOf(p, 1 - axis_);
    if (std::fabs(along) > dist_ + 0.6f || std::fabs(across) > 1.2f) {
      fail(*this, "Stopped the robot: it went too far past the test ends or drifted sideways");
      return true;
    }
    int dir = (iter_ % 2 == 0) ? 1 : -1;
    float power = powers_[iter_ < (int)powers_.size() ? iter_ : powers_.size() - 1];
    float hp = headingPower(r);
    switch (state_) {
      case 0:  // drive
        if (timer_ > 30.0f) { fail(*this, "The robot did not reach the test distance in 30 s: is it moving?"); return true; }
        if ((dir > 0 && std::fabs(along) >= dist_) || (dir < 0 && std::fabs(along) <= 0.3048f)) {
          start_ = p.pos();
          measured_ = Vec2(r.state().vel.vx, r.state().vel.vy).norm();
          state_ = 1;
          timer_ = 0;
          brake(r, dir, hp);
        } else {
          r.drivetrain().drive(axisPower(axis_, power * dir, hp), false);
        }
        break;
      case 1:  // brake
        if (axisVel(r.state().twist, axis_) * dir > 0.0064f && timer_ < 7.0f) {
          brake(r, dir, hp);
        } else {
          data_.push_back({measured_, (p.pos() - start_).norm()});
          ++iter_;
          if (iter_ >= (int)powers_.size()) {
            r.drivetrain().stop(true);
            float lin, quad;
            if (!quadraticFit(data_, lin, quad)) { fail(*this, "Fit failed"); return true; }
            result.values.push_back({"linear", lin});
            result.values.push_back({"quadratic", quad});
            return true;
          }
          state_ = 2;
          timer_ = 0;
        }
        break;
      case 2:  // wait
        r.drivetrain().stop(true);
        if (timer_ > 1.0f) { state_ = 0; timer_ = 0; }
        break;
    }
    char b[48];
    snprintf(b, sizeof b, "trial %d of %d", iter_ + 1, (int)powers_.size());
    status = b;
    return false;
  }
  void brake(Robot& r, int dir, float hp) {
    float b = -0.001f * dir, minBrake = std::fabs(hp) + 0.001f;
    b = dir > 0 ? std::fmin(b, -minBrake) : std::fmax(b, minBrake);
    r.drivetrain().drive(axisPower(axis_, b, hp), false);
  }

 private:
  int axis_;
  float dist_, hLin_, hQuad_, hKP_;
  std::vector<float> powers_;
  std::vector<std::pair<float, float>> data_;
  int iter_ = 0, state_ = 0;
  float timer_ = 0, measured_ = 0;
  Vec2 start_;
};

// ------------------------------------------------------------------ tests

class LoopTest : public Step {  // Line / Curve / Interpolation tests
 public:
  LoopTest(int kind, float d) : kind_(kind), d_(d) {}
  void start(Robot& r) override {
    r.setPose(Pose());
    bool tank = !r.drivetrain().holonomic();
    float d = d_;
    if (kind_ == 0) {
      a_ = line({0, 0}, {d, 0});
      b_ = line({d, 0}, {0, 0});
      if (tank) { a_.tangent(); b_.reverseTangent(); }
      else { a_.constant(0); b_.constant(0); }
    } else {
      a_ = curve({{0, 0}, {d, 0}, {d, d}});
      b_ = curve({{d, d}, {d, 0}, {0, 0}});
      if (kind_ == 1) {
        a_.tangent();
        if (tank) b_.reverseTangent(); else b_.tangent();
      } else {
        a_.constant(180);
        b_.piecewise({{0.5f, HeadingRule::tangent()}, {1.0f, HeadingRule::constant(0)}});
      }
    }
    r.stepFollow(a_);
  }
  bool update(Robot& r, float) override {
    if (kind_ == 2 && !r.drivetrain().holonomic()) { fail(*this, "Interpolation test needs a holonomic drivetrain"); return true; }
    if (stopRequested) {
      result.values.push_back({"laps", (float)laps_});
      result.values.push_back({"maxError", maxErr_});
      return true;
    }
    if (r.atParametricEnd()) {
      forward_ = !forward_;
      if (forward_) ++laps_;
      r.stepFollow(forward_ ? a_ : b_);
    }
    maxErr_ = std::fmax(maxErr_, r.followerDebug().translationalError);
    char b[64];
    snprintf(b, sizeof b, "lap %d, largest error %.1f cm", laps_ + 1, maxErr_ * 100);
    status = b;
    return false;
  }

 private:
  int kind_;
  float d_;
  Path a_, b_;
  bool forward_ = true;
  int laps_ = 0;
  float maxErr_ = 0;
};

class HoldTest : public Step {
 public:
  void start(Robot& r) override { r.setPose(Pose()); r.stepHold(Pose()); }
  bool update(Robot& r, float) override {
    float e = r.pose().pos().norm();
    maxErr_ = std::fmax(maxErr_, e);
    char b[64];
    snprintf(b, sizeof b, "push the robot: error now %.1f cm", e * 100);
    status = b;
    if (!stopRequested) return false;
    result.values.push_back({"maxError", maxErr_});
    return true;
  }

 private:
  float maxErr_ = 0;
};

class OdometryTest : public Step {
 public:
  // power is 0..1. The default is 0.6, not 0.3: drivers like the L298N
  // drop about 2 V inside the chip, so at 30% power many small robots
  // don't move at all.
  explicit OdometryTest(float power) : P(clampf(power, 0.1f, 1.0f)) {}
  void start(Robot& r) override { r.setPose(Pose()); prevH_ = 0; }
  bool update(Robot& r, float dt) override {
    if (stopRequested) { fail(*this, "Stopped"); return true; }
    timer_ += dt;
    bool holo = r.drivetrain().holonomic();
    if (phase_ == 2) {
      float h = r.pose().heading;
      total_ += wrapAngle(h - prevH_);
      prevH_ = h;
    }
    switch (phase_) {
      case 0: r.drivetrain().drive(DrivePowers(P, 0, 0), false); status = "forward"; break;
      case 1: r.drivetrain().drive(DrivePowers(0, holo ? P : 0, 0), false); status = "left"; break;
      case 2: r.drivetrain().drive(DrivePowers(0, 0, P), false); status = "turning"; break;
    }
    if (timer_ > 1.0f) {
      timer_ = 0;
      if (phase_ == 1) { prevH_ = r.pose().heading; total_ = 0; }
      if (++phase_ > 2) {
        r.drivetrain().stop(true);
        const Pose& p = r.pose();
        std::string msg;
        auto check = [&](const char* name, float v, float lo, float hi) {
          msg += name;
          if (v < 0) msg += ": direction flipped. ";
          else if (v < lo) msg += ": resolution too high (moved too little). ";
          else if (v > hi) msg += ": resolution too low (moved too much). ";
          else msg += ": good. ";
          return v >= lo && v <= hi;
        };
        bool ok = check("x", p.x, 0.05f, 3.6f);
        if (holo) ok &= check("y", p.y, 0.05f, 3.6f);
        ok &= check("heading", total_, 0.02f, kTwoPi);
        result.ok = ok;
        result.message = msg;
        result.values.push_back({"x", p.x});
        result.values.push_back({"y", p.y});
        result.values.push_back({"heading", total_});
        return true;
      }
    }
    return false;
  }

 private:
  const float P;
  int phase_ = 0;
  float timer_ = 0, total_ = 0, prevH_ = 0;
};

// ------------------------------------------------------------------ track width check
// Spins counter-clockwise `turns` full turns by odometry, brakes, waits for the
// robot to settle, and reports how far odometry says it turned (odoDeg). The
// page compares that with the real angle the person measures and corrects
// trackWidth: trackWidth * odoDeg / realDeg. Many turns make a small error easy
// to see; the exact stopping point does not matter, since odoDeg is measured.
class TrackWidthCheck : public Step {
 public:
  TrackWidthCheck(float turns, float power)
      : target_(kTwoPi * clampf(turns, 1.0f, 20.0f)), P(clampf(power, 0.15f, 1.0f)) {}
  void start(Robot& r) override { r.setPose(Pose()); prevH_ = r.pose().heading; }
  bool update(Robot& r, float dt) override {
    if (stopRequested) { r.drivetrain().stop(true); fail(*this, "Stopped"); return true; }
    float h = r.pose().heading;
    total_ += wrapAngle(h - prevH_);
    prevH_ = h;
    timer_ += dt;
    if (!stopping_) {
      float left = target_ - total_;
      if (left <= deg2rad(2.0f)) {
        stopping_ = true;
        timer_ = 0;
        r.drivetrain().stop(true);
      } else {
        r.drivetrain().drive(DrivePowers(0, 0, left < deg2rad(45.0f) ? 0.6f * P : P), false);
        if (timer_ > 60.0f) { r.drivetrain().stop(true); fail(*this, "Took over a minute: raise the power"); return true; }
      }
      char b[48];
      snprintf(b, sizeof b, "turned %.0f of %.0f deg", rad2deg(total_), rad2deg(target_));
      status = b;
      return false;
    }
    r.drivetrain().stop(true);
    if (timer_ < 0.8f) { status = "settling"; return false; }
    if (total_ < 0.5f * target_) { fail(*this, "The robot barely turned: check the drivetrain directions"); return true; }
    result.values.push_back({"odoDeg", rad2deg(total_)});
    result.values.push_back({"turns", rad2deg(target_) / 360.0f});
    result.message = "Now measure how far the front and back marks are off the tape line.";
    return true;
  }

 private:
  const float target_, P;
  bool stopping_ = false;
  float timer_ = 0, total_ = 0, prevH_ = 0;
};

// ------------------------------------------------------------------ factory

std::unique_ptr<Step> makeStep(const std::string& n, const Params& p, std::string& err) {
  if (n == "locForward") return std::unique_ptr<Step>(new LocStep(0, param(p, "distance", 1.0f)));
  if (n == "locStrafe") return std::unique_ptr<Step>(new LocStep(1, param(p, "distance", 1.0f)));
  if (n == "locSpin") return std::unique_ptr<Step>(new LocStep(2, param(p, "degrees", 180.0f)));
  if (n == "fwdVelocity") return std::unique_ptr<Step>(new VelocityStep(0, param(p, "distance", 1.2f)));
  if (n == "strafeVelocity") return std::unique_ptr<Step>(new VelocityStep(1, param(p, "distance", 1.2f)));
  if (n == "fwdDecel") return std::unique_ptr<Step>(new DecelStep(0, param(p, "velocity", 0.5f)));
  if (n == "strafeDecel") return std::unique_ptr<Step>(new DecelStep(1, param(p, "velocity", 0.4f)));
  if (n == "headingBraking") return std::unique_ptr<Step>(new HeadingBrakingStep());
  if (n == "headingTuner") return std::unique_ptr<Step>(new SysIdStep(2));
  if (n == "fwdBraking" || n == "strafeBraking")
    return std::unique_ptr<Step>(new BrakingStep(n == "fwdBraking" ? 0 : 1, param(p, "distance", 0.9f),
                                                 param(p, "headLin", 0.05f), param(p, "headQuad", 0.03f),
                                                 param(p, "headKP", 1.0f)));
  if (n == "fwdTranslational") return std::unique_ptr<Step>(new SysIdStep(0));
  if (n == "strafeTranslational") return std::unique_ptr<Step>(new SysIdStep(1));
  if (n == "testLine") return std::unique_ptr<Step>(new LoopTest(0, param(p, "distance", 1.0f)));
  if (n == "testCurve") return std::unique_ptr<Step>(new LoopTest(1, param(p, "distance", 0.8f)));
  if (n == "testInterp") return std::unique_ptr<Step>(new LoopTest(2, param(p, "distance", 0.8f)));
  if (n == "testHold") return std::unique_ptr<Step>(new HoldTest());
  if (n == "locSpinCheck")
    return std::unique_ptr<Step>(new TrackWidthCheck(param(p, "turns", 5.0f), param(p, "power", 40.0f) / 100.0f));
  if (n == "testOdometry") return std::unique_ptr<Step>(new OdometryTest(param(p, "power", 60.0f) / 100.0f));
  err = "unknown step " + n;
  return nullptr;
}

}  // namespace bp
