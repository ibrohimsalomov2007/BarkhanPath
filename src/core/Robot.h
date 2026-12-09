// Barkhan's Pathing - the robot brain: localizer + drivetrain + Foresight
// follower (modes like Pedro's Follower: FOLLOW, HOLD, MANUAL, IDLE) plus the
// auto-tune steps and tests. Board independent.
#pragma once
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "Config.h"
#include "Drivetrain.h"
#include "Foresight.h"
#include "L1.h"
#include "Localizer.h"
#include "Path.h"

namespace bp {

enum class Mode : uint8_t { Idle = 0, Follow, Hold, Manual, MotorTest, Step };
const char* modeName(Mode m);

struct StepResult {
  std::string step;
  bool ok = true;
  std::string message;
  std::vector<std::pair<std::string, float>> values;
  float get(const char* k, float def = 0) const {
    for (auto& v : values) if (v.first == k) return v.second;
    return def;
  }
};

class RobotEvents {
 public:
  virtual ~RobotEvents() = default;
  virtual void onLog(const char* msg) { (void)msg; }
  virtual void onStepDone(const StepResult& r) { (void)r; }
};

class Robot;
class Step {
 public:
  virtual ~Step() = default;
  virtual void start(Robot& r) { (void)r; }
  virtual bool update(Robot& r, float dt) = 0;  // true when finished
  virtual void userStop(Robot& r) { (void)r; stopRequested = true; }
  StepResult result;
  std::string status;  // shown live on the web page
  bool stopRequested = false;
};
using Params = std::map<std::string, float>;
std::unique_ptr<Step> makeStep(const std::string& name, const Params& p, std::string& error);

class Robot {
 public:
  void begin(Config* cfg, Drivetrain* dt, Localizer* loc, IMotor* const motors[4]);
  void applyConfig();  // after editing the config (live values)
  void setEvents(RobotEvents* e) { events_ = e; }
  void update(uint32_t nowUs);
  void setLoopPeriodUs(uint32_t p) { periodUs_ = p; }

  // ---- follower ----
  void follow(const Path& p, bool holdEnd = true);
  void hold(const Pose& p, bool useScaling = false);
  void manual(const DrivePowers& p, bool watchdog = false);
  void stop();
  void motorTest(int i, float power, bool watchdog = true);
  void setPose(const Pose& p) { loc_->setPose(p); }
  // Drive in a straight line to (x, y). Mecanum: heading turns to `headingRad` on the way
  // (or keeps the current heading if hasHeading is false). Tank: faces the travel direction.
  void goTo(Vec2 to, bool hasHeading = false, float headingRad = 0, bool reverse = false);
  void turnTo(float headingRad) { const Pose& p = pose(); hold(Pose(p.x, p.y, headingRad)); }

  // ---- tuning ----
  bool startStep(const std::string& name, const Params& p, std::string& error);
  void userStopStep();
  const Step* step() const { return step_.get(); }

  // ---- state ----
  Mode mode() const { return mode_; }
  bool busy() const;
  bool atParametricEnd() const;
  const MotionState& state() const { return loc_->state(); }
  const Pose& pose() const { return loc_->pose(); }
  const Config& config() const { return *cfg_; }
  const ForesightDebug& followerDebug() const { return l1Active_ ? l1_.debug() : fs_.debug(); }
  Vec2 l1Reference() const { return l1_.referencePoint(); }
  Drivetrain& drivetrain() { return *dt_; }
  Localizer& localizer() { return *loc_; }
  Foresight& foresight() { return fs_; }
  float loopDt() const { return lastDt_; }
  size_t pathIndex() const { return tracker_.index(); }
  void log(const char* m) { if (events_) events_->onLog(m); }

  // used by tuning steps / tests to drive the follower while a step runs
  void stepFollow(const Path& p);
  void stepHold(const Pose& p);
  void stepIdle() { sub_ = Mode::Idle; }

 private:
  void runFollower(Mode& m, float dt);
  void tick(float dt);
  Config* cfg_ = nullptr;
  Drivetrain* dt_ = nullptr;
  Localizer* loc_ = nullptr;
  IMotor* motors_[4] = {nullptr, nullptr, nullptr, nullptr};
  RobotEvents* events_ = nullptr;
  Foresight fs_;
  L1Follower l1_;
  bool l1Active_ = false;
  PathTracker tracker_;
  Pose holdPose_;
  bool holdScaling_ = false, holdEnd_ = true;
  DrivePowers manual_;
  Mode mode_ = Mode::Idle;
  int testMotor_ = 0;
  float testPower_ = 0;
  bool watchdog_ = false;
  uint32_t lastCmdUs_ = 0, nowUs_ = 0, lastTickUs_ = 0, periodUs_ = 10000;
  bool started_ = false;
  float lastDt_ = 0.01f;
  std::unique_ptr<Step> step_;
  Mode sub_ = Mode::Idle;  // follower mode inside a step
};

}  // namespace bp
