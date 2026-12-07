// Host-side tests for Barkhan's Pathing: run the real core (localizers,
// Foresight follower, auto-tuners, protocol) against a simulated robot.
// Build/run: make run
#include <cstdio>
#include <string>
#include <vector>

#include "../../src/core/Protocol.h"
#include "../../src/core/Robot.h"
#include "SimRobot.h"

using namespace bp;

static int failures = 0;
#define CHECK(cond, ...)                                    \
  do {                                                      \
    printf((cond) ? "  PASS: " : "  FAIL: ");               \
    if (!(cond)) failures++;                                \
    printf(__VA_ARGS__);                                    \
    printf("\n");                                           \
  } while (0)

struct Harness : RobotEvents {
  sim::Robot s;
  Config cfg;
  Localizer loc;
  Drivetrain* dt = nullptr;
  Robot robot;
  uint32_t us = 0;
  StepResult last;
  bool stepDone = false;

  Harness(bool mecanum, LocalizerType lt) {
    s.mecanum = mecanum;
    cfg.drive = mecanum ? DriveType::Mecanum : DriveType::Tank2;
    cfg.loc.type = lt;
    cfg.imu.type = (lt == LocalizerType::ThreeWheel) ? ImuType::None : ImuType::BNO055;
    if (lt == LocalizerType::DriveEncoders) {
      s.driveEncoders = true;
      s.k = 0.11;  // half track
      s.enc[0].tpm = s.enc[1].tpm = 1320 / (kPi * 0.065);
      s.enc[1].sign = -1;  // right encoder wired backwards: the tuner must find this
    } else if (lt == LocalizerType::TwoWheelImu) {
      s.podY[0] = 0.07; s.podX[1] = -0.05; s.podAlongY[1] = true; s.podX[0] = 0.02;
      s.enc[1].sign = -1;  // strafe pod reversed
    } else {
      s.podY[0] = 0.12; s.podY[1] = -0.11; s.podX[2] = -0.07;
      s.enc[0].sign = -1;
    }
    s.imu.sign = -1;  // IMU mounted upside down: the tuner must find this
    IMotor* m[4] = {&s.m[0], &s.m[1], &s.m[2], &s.m[3]};
    if (mecanum) dt = new MecanumDrive(m[0], m[1], m[2], m[3]);
    else dt = new TankDrive(m[0], m[1]);
    loc.configure(cfg.loc, &s.enc[0], &s.enc[1], &s.enc[2], cfg.imu.type == ImuType::None ? nullptr : &s.imu,
                  cfg.imu.inverted);
    robot.begin(&cfg, dt, &loc, m);
    robot.setEvents(this);
  }
  ~Harness() { delete dt; }
  void onStepDone(const StepResult& r) override { last = r; stepDone = true; }
  void tick() {
    s.step(0.001);
    us += 1000;
    robot.update(us);
  }
  void run(float sec) { for (int i = 0; i < (int)(sec * 1000); ++i) tick(); }
  // run a robot-driven step until it finishes
  StepResult runStep(const char* name, Params p = {}, float maxSec = 120) {
    std::string err;
    stepDone = false;
    if (!robot.startStep(name, p, err)) { StepResult r; r.ok = false; r.message = err; return r; }
    for (int i = 0; i < (int)(maxSec * 1000) && !stepDone; ++i) tick();
    if (!stepDone) { last = StepResult(); last.ok = false; last.message = "timeout"; }
    run(1.0f);  // let the robot settle between steps
    return last;
  }
  // localizer tuners: the "user" moves the robot by hand, then presses Stop
  StepResult handStep(const char* name, Params p, double vx, double vy, double w, double sec) {
    std::string err;
    stepDone = false;
    robot.startStep(name, p, err);
    s.pushing = true; s.pushVx = vx; s.pushVy = vy; s.pushW = w;
    run((float)sec);
    s.pushing = false; s.vx = s.vy = s.w = 0;
    run(0.1f);
    robot.userStopStep();
    run(0.05f);
    return last;
  }
  void apply(const StepResult& r, std::vector<std::pair<const char*, const char*>> map) {
    for (auto& kv : map)
      visitNumbers(cfg, [&](const char* k, float& v) { if (std::string(k) == kv.second) v = r.get(kv.first); });
    robot.applyConfig();
  }
  void applyAll(const StepResult& r) {  // values named like config keys
    for (auto& kv : r.values) {
      visitNumbers(cfg, [&](const char* k, float& v) { if (kv.first == k) v = kv.second; });
      if (kv.first == "imuInverted") cfg.imu.inverted = kv.second > 0.5f;
    }
    robot.applyConfig();
  }
  float trueErr(float x, float y) const { return std::hypot(s.x - x, s.y - y); }
};

static void tuneLocalizer(Harness& H, const char* label) {
  bool three = H.cfg.loc.type == LocalizerType::ThreeWheel || H.cfg.loc.type == LocalizerType::ThreeWheelImu;
  StepResult r = H.handStep("locForward", {{"distance", 1.0f}}, 0.25, 0, 0, 4.0);
  CHECK(r.ok, "%s push forward: tpm0 %.0f tpm1 %.0f %s", label, r.get("tpm0"), r.get("tpm1"), r.message.c_str());
  H.applyAll(r);
  if (H.s.mecanum) {
    r = H.handStep("locStrafe", {{"distance", 1.0f}}, 0, 0.25, 0, 4.0);
    CHECK(r.ok, "%s push left: %s = %.0f", label, three ? "tpm2" : "tpm1", r.get(three ? "tpm2" : "tpm1"));
    H.applyAll(r);
  }
  r = H.handStep("locSpin", {{"degrees", 180.0f}}, 0, 0, kPi / 4, 4.0);  // exactly 180 deg CCW
  CHECK(r.ok, "%s spin: %s", label, r.message.c_str());
  H.applyAll(r);
  for (auto& kv : r.values) printf("         %s = %.4f\n", kv.first.c_str(), kv.second);

  // check: drive a random-ish route with motors, compare odometry to truth
  H.robot.setPose(Pose((float)H.s.x, (float)H.s.y, (float)H.s.h));
  H.robot.manual(DrivePowers(0.6f, H.s.mecanum ? 0.3f : 0, 0.5f));
  H.run(3);
  H.robot.manual(DrivePowers(-0.4f, H.s.mecanum ? 0.5f : 0, -0.8f));
  H.run(2);
  H.robot.stop();
  H.run(1);
  const Pose& p = H.robot.pose();
  float e = H.trueErr(p.x, p.y);
  float he = std::fabs(wrapAngle(p.heading - (float)H.s.h));
  CHECK(e < 0.02f && he < 0.02f, "%s odometry after tuning: %.1f mm, %.2f deg off", label, e * 1000, rad2deg(he));
}

static void tuneForesight(Harness& H) {
  bool holo = H.s.mecanum;
  StepResult r = H.runStep("fwdVelocity", {{"distance", 1.2f}});
  CHECK(r.ok, "max forward velocity %.3f m/s", r.get("velocity"));
  H.cfg.fs.maxFwdVel = r.get("velocity");
  if (holo) {
    r = H.runStep("strafeVelocity", {{"distance", 1.2f}});
    CHECK(r.ok, "max strafe velocity %.3f m/s", r.get("velocity"));
    H.cfg.fs.maxStrafeVel = r.get("velocity");
  }
  r = H.runStep("fwdDecel", {{"velocity", 0.6f * H.cfg.fs.maxFwdVel}});
  CHECK(r.ok, "natural forward deceleration %.3f m/s^2", r.get("decel"));
  H.cfg.fs.natFwdDecel = r.get("decel");
  if (holo) {
    r = H.runStep("strafeDecel", {{"velocity", 0.6f * H.cfg.fs.maxStrafeVel}});
    CHECK(r.ok, "natural strafe deceleration %.3f m/s^2", r.get("decel"));
    H.cfg.fs.natStrafeDecel = r.get("decel");
  }
  r = H.runStep("headingBraking");
  CHECK(r.ok, "heading braking linear %.4f quadratic %.4f %s", r.get("linear"), r.get("quadratic"), r.message.c_str());
  H.apply(r, {{"linear", "headBrakeLin"}, {"quadratic", "headBrakeQuad"}});
  r = H.runStep("headingTuner");
  CHECK(r.ok && r.get("kP") > 0, "heading kP %.3f %s", r.get("kP"), r.message.c_str());
  H.apply(r, {{"kP", "headingP"}});
  Params bp{{"distance", 0.9f}, {"headLin", H.cfg.fs.headBrakeLin}, {"headQuad", H.cfg.fs.headBrakeQuad},
            {"headKP", H.cfg.fs.headingP}};
  r = H.runStep("fwdBraking", bp);
  CHECK(r.ok, "forward braking linear %.4f quadratic %.4f %s", r.get("linear"), r.get("quadratic"), r.message.c_str());
  H.apply(r, {{"linear", "linBrakeFwd"}, {"quadratic", "quadBrakeFwd"}});
  if (holo) {
    r = H.runStep("strafeBraking", bp);
    CHECK(r.ok, "strafe braking linear %.4f quadratic %.4f %s", r.get("linear"), r.get("quadratic"), r.message.c_str());
    H.apply(r, {{"linear", "linBrakeStrafe"}, {"quadratic", "quadBrakeStrafe"}});
  }
  r = H.runStep("fwdTranslational");
  CHECK(r.ok, "forward translational kP %.2f / %.2f, coast kV %.3f, brake kV %.3f", r.get("primary"),
        r.get("secondary"), r.get("coastKV"), r.get("brakeKV"));
  H.apply(r, {{"primary", "fwdTransPrimary"}, {"secondary", "fwdTransSecondary"}, {"coastKV", "coastKV"},
              {"brakeKV", "brakeKV"}});
  if (holo) {
    r = H.runStep("strafeTranslational");
    CHECK(r.ok, "strafe translational kP %.2f / %.2f", r.get("primary"), r.get("secondary"));
    H.apply(r, {{"primary", "strafeTransPrimary"}, {"secondary", "strafeTransSecondary"}});
  }
}

static float followAndMeasure(Harness& H, const Path& p, float& endErr, float& headErr, float& secs) {
  // true pose = odometry pose here, so measure against the robot's own path
  H.robot.follow(p);
  float maxE = 0;
  int i = 0;
  for (; i < 30000; ++i) {
    H.tick();
    if (i % 10 == 0 && H.robot.mode() == Mode::Follow) maxE = std::fmax(maxE, H.robot.followerDebug().translationalError);
    if (!H.robot.busy()) break;
  }
  secs = i / 1000.0f;
  H.run(1.0f);  // the follower keeps holding the end pose; measure where it settles
  Pose end = p.endPose();
  endErr = H.trueErr(end.x, end.y);
  headErr = rad2deg(std::fabs(wrapAngle((float)H.s.h - end.heading)));
  return maxE;
}

static void pathTests(Harness& H, const char* label) {
  H.robot.stop();
  H.run(1);
  H.robot.setPose(Pose((float)H.s.x, (float)H.s.y, (float)H.s.h));
  // start everything from the true origin for readability
  Pose o((float)H.s.x, (float)H.s.y, (float)H.s.h);
  auto P = [&](float x, float y) { return Vec2(o.x, o.y) + Vec2(x, y).rotated(o.heading); };
  float hd = rad2deg(o.heading);
  float endE, headE, secs, maxE;

  Path line1 = line(P(0, 0), P(1.2f, 0));
  if (H.s.mecanum) line1.constant(hd); else line1.tangent();
  maxE = followAndMeasure(H, line1, endE, headE, secs);
  CHECK(maxE < 0.03f && endE < 0.02f, "%s line 1.2 m: %.1f s, max off-path %.1f cm, stopped %.1f cm from end", label,
        secs, maxE * 100, endE * 100);

  Path back = line(P(1.2f, 0), P(0, 0));
  if (H.s.mecanum) back.constant(hd); else back.reverseTangent();
  maxE = followAndMeasure(H, back, endE, headE, secs);
  CHECK(maxE < 0.03f && endE < 0.02f, "%s line back%s: max off-path %.1f cm, end %.1f cm", label,
        H.s.mecanum ? "" : " (reversed)", maxE * 100, endE * 100);

  Path c = curve({P(0, 0), P(0.8f, 0), P(0.8f, 0.8f)}).tangent();
  maxE = followAndMeasure(H, c, endE, headE, secs);
  CHECK(maxE < 0.05f && endE < 0.02f && headE < 4, "%s quarter-circle curve: max off-path %.1f cm, end %.1f cm, heading %.1f deg",
        label, maxE * 100, endE * 100, headE);

  Path c2 = curve({P(0.8f, 0.8f), P(0.8f, 0), P(0, 0)});
  if (H.s.mecanum) c2.tangent(); else c2.reverseTangent();
  maxE = followAndMeasure(H, c2, endE, headE, secs);
  CHECK(maxE < 0.05f && endE < 0.02f, "%s curve back: max off-path %.1f cm, end %.1f cm", label, maxE * 100, endE * 100);

  if (H.s.mecanum) {
    Path s = chain({curve({P(0, 0), P(0.6f, 0), P(0.6f, 0.5f), P(1.2f, 0.5f)}), line(P(1.2f, 0.5f), P(1.8f, 0.5f))})
                 .linear(hd, hd + 90);
    maxE = followAndMeasure(H, s, endE, headE, secs);
    CHECK(maxE < 0.05f && endE < 0.02f && headE < 3,
          "%s S-curve + line chain, turning 90 deg on the way: %.1f s, max off-path %.1f cm, end %.1f cm, heading %.1f deg",
          label, secs, maxE * 100, endE * 100, headE);
    Path in = curve({P(1.8f, 0.5f), P(1.0f, 0.5f), P(1.0f, -0.3f), P(0, 0)})
                  .piecewise({{0.5f, HeadingRule::tangent()}, {1.0f, HeadingRule::constant(hd)}});
    maxE = followAndMeasure(H, in, endE, headE, secs);
    CHECK(maxE < 0.06f && endE < 0.02f && headE < 3, "%s piecewise heading back to start: max %.1f cm, end %.1f cm, heading %.1f deg",
          label, maxE * 100, endE * 100, headE);
  } else {
    Path s = curve({P(0, 0), P(0.6f, 0), P(0.6f, 0.5f), P(1.2f, 0.5f)}).tangent();
    maxE = followAndMeasure(H, s, endE, headE, secs);
    CHECK(maxE < 0.05f && endE < 0.025f, "%s S-curve: max off-path %.1f cm, end %.1f cm", label, maxE * 100, endE * 100);
  }
  // Hold: push the robot 10 cm sideways/back and let go
  Pose hp = H.robot.pose();
  H.robot.hold(hp);
  H.run(0.5f);
  if (H.s.mecanum) { H.s.x += 0.08; H.s.y += 0.05; }
  else { H.s.x += 0.09 * std::cos(H.s.h); H.s.y += 0.09 * std::sin(H.s.h); }  // a tank can only be pushed along its heading
  H.robot.setPose(Pose((float)H.s.x, (float)H.s.y, (float)H.s.h));
  H.run(3);
  float holdE = H.trueErr(hp.x, hp.y);
  CHECK(holdE < 0.02f, "%s hold: pushed ~9 cm away, came back to %.1f cm", label, holdE * 100);
}

static void testPathMath() {
  printf("Path math\n");
  Curve l({{0, 0}, {2, 0}});
  CHECK(std::fabs(l.length() - 2) < 1e-3f, "line length %.4f", l.length());
  Curve q({{0, 0}, {1, 0}, {1, 1}});
  float t = q.closestParameter({0.9f, 0.2f}, 0.5f);
  Vec2 c = q.get(t);
  float dot = (c - Vec2(0.9f, 0.2f)).dot(q.tangent(t));
  CHECK(std::fabs(dot) < 1e-3f, "closest point is perpendicular (t=%.3f)", t);
  Path p = chain({line({0, 0}, {1, 0}), line({1, 0}, {2, 0})}).linear(0, 90);
  float h = rad2deg(p.segment(1).headingAt(0.0f));
  CHECK(std::fabs(h - 45) < 0.5f, "linear heading across a chain: %.1f deg at the middle", h);
}

static void testProtocol() {
  printf("JSON protocol\n");
  Harness H(true, LocalizerType::TwoWheelImu);
  Protocol proto(H.robot, H.cfg);
  std::vector<std::string> sent;
  bool saved = false, rebooted = false;
  proto.setBroadcast([&](const std::string& s) { sent.push_back(s); });
  proto.setSaver([&](const Config&) { saved = true; return true; });
  proto.setRebooter([&] { rebooted = true; });
  H.robot.setEvents(&proto);
  std::string cj = proto.configJson();
  JsonDocument doc;
  deserializeJson(doc, cj);
  Config c2;
  c2.fs.headingP = 99;
  configFromJson(doc["cfg"], c2);
  CHECK(c2.fs.headingP == H.cfg.fs.headingP && hardwareEqual(c2, H.cfg) && c2.drive == DriveType::Mecanum,
        "config round trip (%zu bytes)", cj.size());
  proto.handle(R"({"t":"setConfig","cfg":{"headingP":2.5,"coastKV":0.9}})");
  CHECK(H.cfg.fs.headingP == 2.5f && !saved && !rebooted, "live tuning without reboot");
  proto.handle(R"({"t":"setConfig","cfg":{"imu":{"type":2}}})");
  CHECK(saved && rebooted, "hardware change saves and reboots");
  proto.handle(R"({"t":"path","segs":[{"pts":[[0,0],[0.5,0],[0.5,0.5]]}],"heading":{"mode":"linear","a":0,"b":90}})");
  CHECK(H.robot.mode() == Mode::Follow, "path command starts following");
  H.run(0.2f);
  std::string tel = proto.telemetryJson();
  CHECK(tel.find("\"mode\":\"follow\"") != std::string::npos && tel.find("\"te\"") != std::string::npos,
        "telemetry (%zu bytes)", tel.size());
  proto.handle(R"({"t":"manual","f":0.5,"s":0,"r":0})");
  H.run(0.2f);
  CHECK(H.robot.mode() == Mode::Manual, "manual drive");
  H.run(0.6f);
  CHECK(H.robot.mode() == Mode::Idle, "watchdog stops the robot when the page goes quiet");
  proto.handle(R"({"t":"step","name":"testOdometry","params":{}})");
  H.run(4);
  bool got = false;
  for (auto& s : sent) got |= s.find("\"stepDone\"") != std::string::npos && s.find("testOdometry") != std::string::npos;
  CHECK(got, "tuning step runs from the page and reports back");
  CHECK(proto.handle("{nope").find("error") != std::string::npos, "bad JSON rejected");
}

int main() {
  testPathMath();

  printf("\nMECANUM + two pods + IMU (strafe pod and IMU mounted reversed)\n");
  {
    Harness H(true, LocalizerType::TwoWheelImu);
    tuneLocalizer(H, "two-wheel");
    printf(" Foresight auto-tune\n");
    tuneForesight(H);
    printf(" Paths\n");
    pathTests(H, "mecanum");
    StepResult r = H.runStep("testOdometry");
    CHECK(r.ok, "odometry test: %s", r.message.c_str());
  }
  printf("\nMECANUM + three pods (left pod reversed)\n");
  {
    Harness H(true, LocalizerType::ThreeWheel);
    tuneLocalizer(H, "three-wheel");
    tuneForesight(H);
    pathTests(H, "mecanum/3-pod");
  }
  printf("\nTANK + drive encoders + IMU (right encoder and IMU reversed)\n");
  {
    Harness H(false, LocalizerType::DriveEncoders);
    tuneLocalizer(H, "tank");
    printf(" Foresight auto-tune (forward + heading steps)\n");
    tuneForesight(H);
    printf(" Paths\n");
    pathTests(H, "tank");
  }
  printf("\n");
  testProtocol();
  printf("\n%s (%d failures)\n", failures ? "SOME TESTS FAILED" : "ALL TESTS PASSED", failures);
  return failures ? 1 : 0;
}
