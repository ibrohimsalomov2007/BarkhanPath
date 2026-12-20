// Host-side tests for Barkhan's Pathing: run the real core (localizers,
// Foresight follower, auto-tuners, protocol) against a simulated robot.
// Build/run: make run
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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

static std::vector<Vec2> sampled(const Path& p) {
  std::vector<Vec2> pts;
  for (size_t i = 0; i < p.size(); ++i) {
    const Curve& c = p.segment(i).curve;
    int n = std::max(2, (int)(c.length() / 0.002f));
    for (int k = 0; k <= n; ++k) pts.push_back(c.get(c.parameter((float)k / n)));
  }
  return pts;
}
static float offPath(const std::vector<Vec2>& pts, Vec2 q) {
  float best = 1e9f;
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    Vec2 a = pts[i], d = pts[i + 1] - a;
    float t = clampf((q - a).dot(d) / std::fmax(d.norm2(), 1e-12f), 0, 1);
    best = std::fmin(best, (a + d * t - q).norm());
  }
  return best;
}

// Optional trajectory recording for the paper's plots: set BP_TRACE_DIR to a
// folder and every followAndMeasure() run writes <name>_path.csv (the path)
// and <name>_run.csv (time, true position, distance from the path).
static std::string gTraceName;
static void traceWrite(const char* suffix, const std::string& body) {
  const char* dir = std::getenv("BP_TRACE_DIR");
  if (!dir || gTraceName.empty()) return;
  std::string name = gTraceName;
  for (char& ch : name) if (ch == '/') ch = '-';
  std::string fn = std::string(dir) + "/" + name + suffix;
  if (FILE* f = std::fopen(fn.c_str(), "w")) { std::fputs(body.c_str(), f); std::fclose(f); }
}

static float followAndMeasure(Harness& H, const Path& p, float& endErr, float& headErr, float& secs) {
  // true pose = odometry pose here, so measure against the robot's own path
  H.robot.follow(p);
  float maxE = 0;
  int i = 0;
  bool tracing = std::getenv("BP_TRACE_DIR") && !gTraceName.empty();
  std::vector<Vec2> pts;
  std::string run = "t,x,y,off\n";
  char buf[96];
  if (tracing) pts = sampled(p);
  auto record = [&](int ms) {
    if (!tracing || ms % 10 != 0) return;
    Vec2 q((float)H.s.x, (float)H.s.y);
    snprintf(buf, sizeof buf, "%.3f,%.5f,%.5f,%.5f\n", ms / 1000.0f, q.x, q.y, offPath(pts, q));
    run += buf;
  };
  for (; i < 30000; ++i) {
    H.tick();
    record(i);
    if (i % 10 == 0 && H.robot.mode() == Mode::Follow) maxE = std::fmax(maxE, H.robot.followerDebug().translationalError);
    if (!H.robot.busy()) break;
  }
  secs = i / 1000.0f;
  for (int k = 1; k <= 1000; ++k) { H.tick(); record(i + k); }  // the follower holds the end pose; measure where it settles
  if (tracing) {
    std::string path = "x,y\n";
    for (size_t k = 0; k < pts.size(); k += 5) { snprintf(buf, sizeof buf, "%.5f,%.5f\n", pts[k].x, pts[k].y); path += buf; }
    snprintf(buf, sizeof buf, "%.5f,%.5f\n", pts.back().x, pts.back().y); path += buf;
    traceWrite("_path.csv", path);
    traceWrite("_run.csv", run);
  }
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
  gTraceName = std::string(label) + "_line"; maxE = followAndMeasure(H, line1, endE, headE, secs);
  CHECK(maxE < 0.03f && endE < 0.02f, "%s line 1.2 m: %.1f s, max off-path %.1f cm, stopped %.1f cm from end", label,
        secs, maxE * 100, endE * 100);

  Path back = line(P(1.2f, 0), P(0, 0));
  if (H.s.mecanum) back.constant(hd); else back.reverseTangent();
  gTraceName = std::string(label) + "_lineback"; maxE = followAndMeasure(H, back, endE, headE, secs);
  CHECK(maxE < 0.03f && endE < 0.02f, "%s line back%s: max off-path %.1f cm, end %.1f cm", label,
        H.s.mecanum ? "" : " (reversed)", maxE * 100, endE * 100);

  Path c = curve({P(0, 0), P(0.8f, 0), P(0.8f, 0.8f)}).tangent();
  gTraceName = std::string(label) + "_quarter"; maxE = followAndMeasure(H, c, endE, headE, secs);
  CHECK(maxE < 0.05f && endE < 0.02f && headE < 4, "%s quarter-circle curve: max off-path %.1f cm, end %.1f cm, heading %.1f deg",
        label, maxE * 100, endE * 100, headE);

  Path c2 = curve({P(0.8f, 0.8f), P(0.8f, 0), P(0, 0)});
  if (H.s.mecanum) c2.tangent(); else c2.reverseTangent();
  gTraceName = std::string(label) + "_quarterback"; maxE = followAndMeasure(H, c2, endE, headE, secs);
  CHECK(maxE < 0.05f && endE < 0.02f, "%s curve back: max off-path %.1f cm, end %.1f cm", label, maxE * 100, endE * 100);

  if (H.s.mecanum) {
    Path s = chain({curve({P(0, 0), P(0.6f, 0), P(0.6f, 0.5f), P(1.2f, 0.5f)}), line(P(1.2f, 0.5f), P(1.8f, 0.5f))})
                 .linear(hd, hd + 90);
    gTraceName = std::string(label) + "_scurve"; maxE = followAndMeasure(H, s, endE, headE, secs);
    CHECK(maxE < 0.05f && endE < 0.02f && headE < 3,
          "%s S-curve + line chain, turning 90 deg on the way: %.1f s, max off-path %.1f cm, end %.1f cm, heading %.1f deg",
          label, secs, maxE * 100, endE * 100, headE);
    Path in = curve({P(1.8f, 0.5f), P(1.0f, 0.5f), P(1.0f, -0.3f), P(0, 0)})
                  .piecewise({{0.5f, HeadingRule::tangent()}, {1.0f, HeadingRule::constant(hd)}});
    gTraceName = std::string(label) + "_curveback"; maxE = followAndMeasure(H, in, endE, headE, secs);
    CHECK(maxE < 0.06f && endE < 0.02f && headE < 3, "%s piecewise heading back to start: max %.1f cm, end %.1f cm, heading %.1f deg",
          label, maxE * 100, endE * 100, headE);
  } else {
    Path s = curve({P(0, 0), P(0.6f, 0), P(0.6f, 0.5f), P(1.2f, 0.5f)}).tangent();
    gTraceName = std::string(label) + "_scurve"; maxE = followAndMeasure(H, s, endE, headE, secs);
    CHECK(maxE < 0.05f && endE < 0.025f, "%s S-curve: max off-path %.1f cm, end %.1f cm", label, maxE * 100, endE * 100);
  }
  gTraceName.clear();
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


// ---------------------------------------------------------------- L1 vs Foresight
// Same tank robot, same tuning, same paths. L1 guidance (Park, Deyst & How 2004)
// with the braking-limited speed profile against Foresight, in normal conditions
// and with the changes that hurt real robots: a starting offset, a weaker battery
// and a grippier floor (both without re-tuning).

struct RunResult { float maxOff = 0, rmsOff = 0, stopErr = 0, endErr = 0, secs = 0; bool ok = false; };

static RunResult runOnce(Harness& H, const Path& p, Pose start) {
  H.robot.stop();
  H.s.x = start.x; H.s.y = start.y; H.s.h = start.heading;
  H.s.vx = H.s.vy = H.s.w = 0;
  // teleporting makes the IMU jump; let the localizer take that in, then reset the pose
  H.run(0.05f);
  H.robot.setPose(start);
  H.run(0.3f);  // velocity estimate settles back to zero
  H.robot.setPose(start);
  std::vector<Vec2> pts = sampled(p);
  Pose end = p.endPose();
  RunResult r;
  H.robot.follow(p);
  double sum = 0;
  int n = 0, i = 0;
  bool stopped = false;
  for (; i < 20000; ++i) {
    H.tick();
    if (H.robot.mode() == Mode::Follow) {
      if (i % 5 == 0) {
        float e = offPath(pts, Vec2((float)H.s.x, (float)H.s.y));
        r.maxOff = std::fmax(r.maxOff, e);
        sum += e * e; ++n;
      }
    } else if (!stopped) {
      stopped = true;
      r.secs = i / 1000.0f;
      r.stopErr = H.trueErr(end.x, end.y);  // where the follower itself brought the robot
    }
    if (!H.robot.busy()) break;
  }
  if (!stopped) { r.secs = i / 1000.0f; r.stopErr = H.trueErr(end.x, end.y); }
  H.run(1.0f);
  r.endErr = H.trueErr(end.x, end.y);
  r.rmsOff = n ? (float)std::sqrt(sum / n) : 0;
  r.ok = i < 20000;
  return r;
}

static void compareFollowers(Harness& H) {
  struct NamedPath { const char* name; Path p; Pose start; };
  std::vector<NamedPath> paths = {
      {"line 1.2 m", line({0, 0}, {1.2f, 0}).tangent(), Pose(0, 0, 0)},
      {"line back (reverse)", line({1.2f, 0}, {0, 0}).reverseTangent(), Pose(1.2f, 0, 0)},
      {"quarter circle", curve({{0, 0}, {0.8f, 0}, {0.8f, 0.8f}}).tangent(), Pose(0, 0, 0)},
      {"U-turn", curve({{0, 0}, {0.9f, 0}, {0.9f, 0.7f}, {0, 0.7f}}).tangent(), Pose(0, 0, 0)},
      {"S-curve", curve({{0, 0}, {0.6f, 0}, {0.6f, 0.5f}, {1.2f, 0.5f}}).tangent(), Pose(0, 0, 0)},
      {"S + line chain",
       chain({curve({{0, 0}, {0.6f, 0}, {0.6f, 0.5f}, {1.2f, 0.5f}}), line({1.2f, 0.5f}, {2.0f, 0.5f})}).tangent(),
       Pose(0, 0, 0)},
  };
  struct Cond { const char* name; float offset; double vFree, fric, visc; };
  const double v0 = H.s.vFree, fx0 = H.s.fricX, fw0 = H.s.fricW, vx0 = H.s.viscX, vw0 = H.s.viscW;
  std::vector<Cond> conds = {
      {"normal", 0, 1.0, 1.0, 1.0},
      {"starts 8 cm off the path", 0.08f, 1.0, 1.0, 1.0},
      {"battery 20% weaker", 0, 0.8, 1.0, 1.0},
      {"grippy floor (friction x1.6)", 0, 1.0, 1.6, 1.5},
  };
  struct Fol { const char* name; bool l1; float L1; };
  std::vector<Fol> fols = {{"Foresight", false, 0}, {"L1 0.20 m", true, 0.20f}, {"L1 0.30 m", true, 0.30f},
                           {"L1 0.45 m", true, 0.45f}};
  printf("  columns: max / RMS off-path (cm), stop error when the follower finished (cm),\n"
         "           end error after holding 1 s (cm), time to finish (s)\n");
  float worstL1Nominal = 0;
  for (auto& cd : conds) {
    printf("\n  == %s ==\n", cd.name);
    H.s.vFree = v0 * cd.vFree;
    H.s.fricX = fx0 * cd.fric; H.s.fricW = fw0 * cd.fric;
    H.s.viscX = vx0 * cd.visc; H.s.viscW = vw0 * cd.visc;
    printf("  %-22s", "path");
    for (auto& f : fols) printf(" | %-27s", f.name);
    printf("\n");
    float sumMax[8] = {0}, sumStop[8] = {0};
    for (auto& np : paths) {
      printf("  %-22s", np.name);
      Pose st = np.start;
      Vec2 lateral = Vec2::polar(1, st.heading + kPi / 2) * cd.offset;
      st.x += lateral.x; st.y += lateral.y;
      for (size_t k = 0; k < fols.size(); ++k) {
        H.cfg.fs.useL1 = fols[k].l1;
        if (fols[k].l1) H.cfg.fs.l1Distance = fols[k].L1;
        RunResult r = runOnce(H, np.p, st);
        printf(" | %4.1f/%4.1f %4.1f %4.1f %4.2fs%s", r.maxOff * 100, r.rmsOff * 100, r.stopErr * 100, r.endErr * 100,
               r.secs, r.ok ? " " : "!");
        sumMax[k] += r.maxOff; sumStop[k] += r.stopErr;
        if (cd.offset == 0 && cd.vFree == 1.0 && cd.fric == 1.0 && fols[k].l1 && fols[k].L1 == 0.30f)
          worstL1Nominal = std::fmax(worstL1Nominal, std::fmax(r.maxOff, r.endErr));
      }
      printf("\n");
    }
    printf("  %-22s", "average");
    for (size_t k = 0; k < fols.size(); ++k)
      printf(" | max %4.1f  stop %4.1f        ", sumMax[k] / paths.size() * 100, sumStop[k] / paths.size() * 100);
    printf("\n");
  }
  H.s.vFree = v0; H.s.fricX = fx0; H.s.fricW = fw0; H.s.viscX = vx0; H.s.viscW = vw0;
  H.cfg.fs.useL1 = false;
  H.cfg.fs.l1Distance = 0.3f;
  CHECK(worstL1Nominal < 0.05f, "L1 (0.30 m) follows every path within %.1f cm in normal conditions",
        worstL1Nominal * 100);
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
  printf("Web page\n");
  CHECK(std::system("python3 ../tools/make_webui_gz.py --check > /dev/null") == 0,
        "compressed page (WebUiGz.h) matches WebUi.h");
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
  printf("\nTANK + drive encoders, no IMU: track width check\n");
  {
    Harness H(false, LocalizerType::DriveEncoders);
    H.cfg.imu.type = ImuType::None;
    H.loc.configure(H.cfg.loc, &H.s.enc[0], &H.s.enc[1], &H.s.enc[2], nullptr, false);
    const float tpm = (float)(1320 / (kPi * 0.065)), trueTw = 0.22f;
    H.cfg.loc.ticksPerMeter[0] = tpm;
    H.cfg.loc.ticksPerMeter[1] = -tpm;
    H.cfg.loc.trackWidth = trueTw * 1.02f;  // 2% off, like a slightly wrong Spin step
    H.robot.applyConfig();
    double h0 = H.s.h;
    StepResult r = H.runStep("locSpinCheck", {{"turns", 5.0f}, {"power", 40.0f}});
    double realDeg = (H.s.h - h0) * 180.0 / kPi;
    CHECK(r.ok && std::fabs(r.get("turns") - 5.0f) < 1e-3f, "track width check ran: %s", r.message.c_str());
    CHECK(std::fabs(realDeg - 1800.0) < 60.0, "stopped near 5 turns: real %.1f deg, odometry %.1f deg", realDeg, r.get("odoDeg"));
    // what the page does with the measured real angle
    float fixedTw = H.cfg.loc.trackWidth * r.get("odoDeg") / (float)realDeg;
    CHECK(std::fabs(fixedTw - trueTw) < 0.0005f, "corrected track width %.4f m (true %.4f, set %.4f)", fixedTw, trueTw,
          H.cfg.loc.trackWidth);
  }
  printf("\nTANK + drive encoders + IMU (right encoder and IMU reversed)\n");
  {
    Harness H(false, LocalizerType::DriveEncoders);
    tuneLocalizer(H, "tank");
    printf(" Foresight auto-tune (forward + heading steps)\n");
    tuneForesight(H);
    printf(" Paths\n");
    pathTests(H, "tank");
    printf("  track width from the spin tuner: %.3f m (true %.3f)\n", H.cfg.loc.trackWidth, 2 * H.s.k);
    printf("\n L1 guidance vs Foresight (same robot, same tuning)\n");
    compareFollowers(H);
  }
  printf("\n");
  testProtocol();
  printf("\n%s (%d failures)\n", failures ? "SOME TESTS FAILED" : "ALL TESTS PASSED", failures);
  return failures ? 1 : 0;
}
