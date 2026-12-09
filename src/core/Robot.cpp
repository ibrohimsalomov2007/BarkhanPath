// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing, BSD-3-Clause.
#include "Robot.h"

namespace bp {

const char* modeName(Mode m) {
  switch (m) {
    case Mode::Idle: return "idle";
    case Mode::Follow: return "follow";
    case Mode::Hold: return "hold";
    case Mode::Manual: return "manual";
    case Mode::MotorTest: return "motor_test";
    case Mode::Step: return "tuning";
  }
  return "?";
}

void Robot::begin(Config* cfg, Drivetrain* dt, Localizer* loc, IMotor* const motors[4]) {
  cfg_ = cfg;
  dt_ = dt;
  loc_ = loc;
  for (int i = 0; i < 4; ++i) motors_[i] = motors[i];
  fs_.setConfig(&cfg_->fs);
  l1_.setConfig(cfg_);
  applyConfig();
  stop();
}

void Robot::applyConfig() {
  dt_->maxPower = clampf(cfg_->maxPower, 0.05f, 1.0f);
  loc_->apply(cfg_->loc, cfg_->imu.inverted);
}

void Robot::follow(const Path& p, bool holdEnd) {
  if (p.empty()) { log("Path is empty"); return; }
  step_.reset();
  tracker_.start(p);
  fs_.reset();
  l1_.reset();
  holdEnd_ = holdEnd;
  mode_ = Mode::Follow;
  watchdog_ = false;
}

void Robot::hold(const Pose& p, bool useScaling) {
  if (mode_ != Mode::Step) step_.reset();
  holdPose_ = p;
  holdScaling_ = useScaling;
  fs_.reset();
  mode_ = Mode::Hold;
  watchdog_ = false;
}

void Robot::manual(const DrivePowers& p, bool watchdog) {
  if (mode_ != Mode::Step) step_.reset();
  manual_ = p;
  mode_ = Mode::Manual;
  watchdog_ = watchdog;
  lastCmdUs_ = nowUs_;
}

void Robot::goTo(Vec2 to, bool hasHeading, float headingRad, bool reverse) {
  const Pose cur = pose();
  if ((to - cur.pos()).norm() < 0.01f) {
    hold(Pose(to.x, to.y, hasHeading ? headingRad : cur.heading));
    return;
  }
  Path p = line(cur.pos(), to);
  if (!dt_->holonomic()) {
    if (reverse) p.reverseTangent(); else p.tangent();
  } else if (hasHeading) {
    p.linear(rad2deg(cur.heading), rad2deg(headingRad));
  } else {
    p.constant(rad2deg(cur.heading));
  }
  follow(p);
}

void Robot::stop() {
  step_.reset();
  sub_ = Mode::Idle;
  mode_ = Mode::Idle;
  watchdog_ = false;
  if (dt_) dt_->stop(true);
}

void Robot::motorTest(int i, float power, bool watchdog) {
  if (i < 0 || i >= cfg_->motorCount()) return;
  step_.reset();
  mode_ = Mode::MotorTest;
  testMotor_ = i;
  testPower_ = clampf(power, -1, 1);
  watchdog_ = watchdog;
  lastCmdUs_ = nowUs_;
}

bool Robot::startStep(const std::string& name, const Params& p, std::string& error) {
  auto s = makeStep(name, p, error);
  if (!s) return false;
  stop();
  step_ = std::move(s);
  mode_ = Mode::Step;
  step_->result.step = name;
  step_->start(*this);
  return true;
}

void Robot::userStopStep() {
  if (step_) step_->userStop(*this);
  else stop();
}

bool Robot::busy() const {
  if (mode_ == Mode::Step) return true;
  if (mode_ == Mode::Follow) return true;
  if (mode_ == Mode::Hold) return fs_.isBusy();
  return false;
}

void Robot::stepFollow(const Path& p) {
  tracker_.start(p);
  fs_.reset();
  sub_ = Mode::Follow;
}

void Robot::stepHold(const Pose& p) {
  holdPose_ = p;
  holdScaling_ = false;
  fs_.reset();
  sub_ = Mode::Hold;
}

bool Robot::atParametricEnd() const {
  Mode m = mode_ == Mode::Step ? sub_ : mode_;
  if (m != Mode::Follow) return true;
  if (tracker_.remaining() > 1) return false;
  return fs_.atParametricEnd();
}

void Robot::update(uint32_t nowUs) {
  nowUs_ = nowUs;
  if (!started_) { started_ = true; lastTickUs_ = nowUs; return; }
  uint32_t el = nowUs - lastTickUs_;
  if (el < periodUs_) return;
  lastTickUs_ = nowUs;
  float dt = el * 1e-6f;
  if (dt > 0.05f) dt = 0.05f;
  lastDt_ = dt;
  tick(dt);
}

void Robot::runFollower(Mode& m, float dt) {
  // L1 is for normal path following on tank robots; tuning steps always use Foresight.
  l1Active_ = m == Mode::Follow && &m != &sub_ && cfg_->fs.useL1 && !dt_->holonomic();
  if (m == Mode::Follow) {
    if (tracker_.done()) {
      if (holdEnd_ || &m == &sub_) {
        holdPose_ = tracker_.endPose();
        holdScaling_ = false;
        fs_.reset();
        m = Mode::Hold;
        l1Active_ = false;
      } else {
        stop();
        return;
      }
    } else {
      DrivePowers p = l1Active_ ? l1_.calculatePath(tracker_, loc_->state(), dt)
                                : fs_.calculatePath(*dt_, tracker_, loc_->state(), dt);
      dt_->drive(p, false);
      return;
    }
  }
  if (m == Mode::Hold) dt_->drive(fs_.calculateHold(*dt_, holdPose_, loc_->state(), holdScaling_, dt), false);
}

void Robot::tick(float dt) {
  loc_->update(dt);
  if (watchdog_ && (uint32_t)(nowUs_ - lastCmdUs_) > 500000) {
    stop();
    log("Stopped: lost contact with the controller");
  }
  // The tuning step decides what to do; it may command the follower below.
  if (mode_ == Mode::Step && step_) {
    if (step_->update(*this, dt)) {
      StepResult r = step_->result;
      step_.reset();
      sub_ = Mode::Idle;
      if (mode_ == Mode::Step) mode_ = Mode::Idle;
      dt_->stop(true);
      if (events_) events_->onStepDone(r);
      return;
    }
    if (sub_ == Mode::Follow || sub_ == Mode::Hold) runFollower(sub_, dt);
    return;
  }
  switch (mode_) {
    case Mode::Follow:
    case Mode::Hold: runFollower(mode_, dt); break;
    case Mode::Manual: dt_->drive(manual_, true); break;
    case Mode::MotorTest:
      for (int i = 0; i < 4; ++i)
        if (motors_[i]) { motors_[i]->setZeroBrake(true); motors_[i]->setPower(i == testMotor_ ? testPower_ : 0); }
      break;
    case Mode::Idle: dt_->stop(true); break;
    case Mode::Step: mode_ = Mode::Idle; break;
  }
}

}  // namespace bp
