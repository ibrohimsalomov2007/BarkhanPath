#include "Protocol.h"

#include <cmath>

namespace bp {

static const char* kVersion = "0.2.0";
static float r4(float v) { return std::round(v * 10000.0f) / 10000.0f; }

template <typename T>
static void getNum(JsonObjectConst o, const char* key, T& dst) {
  JsonVariantConst v = o[key];
  if (!v.isNull() && (v.is<float>() || v.is<int>() || v.is<bool>())) dst = v.as<T>();
}
static void getStr(JsonObjectConst o, const char* key, std::string& dst) {
  JsonVariantConst v = o[key];
  if (v.is<const char*>()) dst = v.as<const char*>();
}

void configToJson(const Config& cc, JsonObject o) {
  Config& c = const_cast<Config&>(cc);
  o["drive"] = (int)c.drive;
  JsonArray ms = o["motors"].to<JsonArray>();
  for (int i = 0; i < 4; ++i) {
    JsonObject m = ms.add<JsonObject>();
    m["drv"] = (int)c.motors[i].driver;
    m["pwm"] = c.motors[i].pinPwm;
    m["a"] = c.motors[i].pinA;
    m["b"] = c.motors[i].pinB;
    m["inv"] = c.motors[i].inverted;
  }
  o["pwmFreq"] = c.pwmFreq;
  o["locType"] = (int)c.loc.type;
  JsonArray es = o["enc"].to<JsonArray>();
  for (int i = 0; i < 3; ++i) {
    JsonObject e = es.add<JsonObject>();
    e["a"] = c.loc.enc[i].pinA;
    e["b"] = c.loc.enc[i].pinB;
  }
  JsonObject imu = o["imu"].to<JsonObject>();
  imu["type"] = (int)c.imu.type;
  imu["sda"] = c.imu.sda;
  imu["scl"] = c.imu.scl;
  visitNumbers(c, [&](const char* k, float& v) { o[k] = v; });
  visitFlags(c, [&](const char* k, bool& v) { o[k] = v; });
  JsonObject w = o["wifi"].to<JsonObject>();
  w["mode"] = c.wifi.mode;
  w["ssid"] = c.wifi.ssid;
  w["pass"] = c.wifi.password;
  w["apSsid"] = c.wifi.apSsid;
  w["apPass"] = c.wifi.apPassword;
  w["host"] = c.wifi.hostname;
}

void configFromJson(JsonObjectConst o, Config& c) {
  int drive = (int)c.drive;
  getNum(o, "drive", drive);
  if (drive >= 0 && drive <= 2) c.drive = (DriveType)drive;
  JsonArrayConst ms = o["motors"];
  for (size_t i = 0; i < 4 && i < ms.size(); ++i) {
    JsonObjectConst m = ms[i];
    int drv = (int)c.motors[i].driver;
    getNum(m, "drv", drv);
    if (drv >= 0 && drv <= 2) c.motors[i].driver = (DriverType)drv;
    getNum(m, "pwm", c.motors[i].pinPwm);
    getNum(m, "a", c.motors[i].pinA);
    getNum(m, "b", c.motors[i].pinB);
    getNum(m, "inv", c.motors[i].inverted);
  }
  getNum(o, "pwmFreq", c.pwmFreq);
  int lt = (int)c.loc.type;
  getNum(o, "locType", lt);
  if (lt >= 0 && lt <= 3) c.loc.type = (LocalizerType)lt;
  JsonArrayConst es = o["enc"];
  for (size_t i = 0; i < 3 && i < es.size(); ++i) {
    getNum(es[i].as<JsonObjectConst>(), "a", c.loc.enc[i].pinA);
    getNum(es[i].as<JsonObjectConst>(), "b", c.loc.enc[i].pinB);
  }
  JsonObjectConst imu = o["imu"];
  if (!imu.isNull()) {
    int t = (int)c.imu.type;
    getNum(imu, "type", t);
    if (t >= 0 && t <= 2) c.imu.type = (ImuType)t;
    getNum(imu, "sda", c.imu.sda);
    getNum(imu, "scl", c.imu.scl);
  }
  visitNumbers(c, [&](const char* k, float& v) { getNum(o, k, v); });
  visitFlags(c, [&](const char* k, bool& v) { getNum(o, k, v); });
  JsonObjectConst w = o["wifi"];
  if (!w.isNull()) {
    getNum(w, "mode", c.wifi.mode);
    getStr(w, "ssid", c.wifi.ssid);
    getStr(w, "pass", c.wifi.password);
    getStr(w, "apSsid", c.wifi.apSsid);
    getStr(w, "apPass", c.wifi.apPassword);
    getStr(w, "host", c.wifi.hostname);
  }
}

bool hardwareEqual(const Config& a, const Config& b) {
  if (a.drive != b.drive || a.pwmFreq != b.pwmFreq || a.slowDecay != b.slowDecay) return false;
  for (int i = 0; i < 4; ++i) {
    const MotorConfig &x = a.motors[i], &y = b.motors[i];
    if (x.driver != y.driver || x.pinPwm != y.pinPwm || x.pinA != y.pinA || x.pinB != y.pinB ||
        x.inverted != y.inverted)
      return false;
  }
  if (a.loc.type != b.loc.type) return false;
  for (int i = 0; i < 3; ++i)
    if (a.loc.enc[i].pinA != b.loc.enc[i].pinA || a.loc.enc[i].pinB != b.loc.enc[i].pinB) return false;
  if (a.imu.type != b.imu.type || a.imu.sda != b.imu.sda || a.imu.scl != b.imu.scl) return false;
  const WifiConfig &w = a.wifi, &v = b.wifi;
  return w.mode == v.mode && w.ssid == v.ssid && w.password == v.password && w.apSsid == v.apSsid &&
         w.apPassword == v.apPassword && w.hostname == v.hostname;
}

static bool headingFromJson(JsonObjectConst h, HeadingRule& r) {
  if (h.isNull()) return false;
  std::string m = h["mode"] | "tangent";
  float a = h["a"] | 0.0f, b = h["b"] | 0.0f;
  if (m == "reverse") r = HeadingRule::reverseTangent();
  else if (m == "constant") r = HeadingRule::constant(a);
  else if (m == "linear") r = HeadingRule::linear(a, b);
  else if (m == "facing") r = HeadingRule::facing({h["x"] | 0.0f, h["y"] | 0.0f});
  else r = HeadingRule::tangent();
  return true;
}

bool pathFromJson(JsonObjectConst o, Path& out) {
  out = Path();
  for (JsonObjectConst s : o["segs"].as<JsonArrayConst>()) {
    std::vector<Vec2> pts;
    for (JsonArrayConst p : s["pts"].as<JsonArrayConst>()) pts.push_back({p[0] | 0.0f, p[1] | 0.0f});
    if (pts.size() < 2) continue;
    Path seg = curve(pts);
    HeadingRule r;
    if (headingFromJson(s["h"], r)) seg.setHeading(r);
    out.then(seg);
  }
  HeadingRule r;
  if (headingFromJson(o["heading"], r)) out.setHeading(r);
  return !out.empty();
}

// ------------------------------------------------------------------ Protocol

void Protocol::broadcast(JsonDocument& doc) {
  if (!send_) return;
  std::string out;
  serializeJson(doc, out);
  send_(out);
}

std::string Protocol::configJson() const {
  JsonDocument doc;
  doc["t"] = "config";
  configToJson(cfg_, doc["cfg"].to<JsonObject>());
  doc["board"] = board_;
  doc["version"] = kVersion;
  doc["platform"] = platform_;
  doc["imuOk"] = robot_.localizer().hasImu();
  std::string out;
  serializeJson(doc, out);
  return out;
}

std::string Protocol::telemetryJson() const {
  const MotionState& s = robot_.state();
  const ForesightDebug& d = robot_.followerDebug();
  JsonDocument doc;
  doc["t"] = "tel";
  doc["x"] = r4(s.pose.x);
  doc["y"] = r4(s.pose.y);
  doc["h"] = r4(rad2deg(s.pose.heading));
  doc["vx"] = r4(s.twist.vx);
  doc["vy"] = r4(s.twist.vy);
  doc["w"] = r4(rad2deg(s.twist.w));
  doc["mode"] = modeName(robot_.mode());
  doc["busy"] = robot_.busy();
  JsonArray tk = doc["ticks"].to<JsonArray>();
  for (int i = 0; i < 3; ++i) tk.add(robot_.localizer().rawTicks(i));
  doc["imu"] = r4(rad2deg(robot_.localizer().imuHeading()));
  JsonArray wp = doc["wheels"].to<JsonArray>();
  for (int i = 0; i < robot_.drivetrain().wheelCount(); ++i) wp.add(r4(robot_.drivetrain().wheelPower(i)));
  if (robot_.mode() == Mode::Follow || robot_.mode() == Mode::Hold || robot_.mode() == Mode::Step) {
    doc["cx"] = r4(d.closest.x);
    doc["cy"] = r4(d.closest.y);
    doc["te"] = r4(d.translationalError);
    doc["he"] = r4(rad2deg(d.headingError));
    doc["tv"] = r4(d.targetVelocity);
    doc["brk"] = d.braking;
  }
  if (const Step* st = robot_.step()) doc["step"] = st->status;
  std::string out;
  serializeJson(doc, out);
  return out;
}

static std::string simple(const char* type, const char* key = nullptr, const char* val = nullptr) {
  JsonDocument doc;
  doc["t"] = type;
  if (key) doc[key] = val;
  std::string out;
  serializeJson(doc, out);
  return out;
}

std::string Protocol::handle(const std::string& msg) {
  JsonDocument in;
  if (deserializeJson(in, msg)) return simple("error", "msg", "bad JSON");
  JsonObjectConst o = in.as<JsonObjectConst>();
  std::string t = o["t"] | "";
  const Pose& cur = robot_.pose();

  if (t == "stop") {
    robot_.stop();
  } else if (t == "manual") {
    robot_.manual(DrivePowers(o["f"] | 0.0f, o["s"] | 0.0f, o["r"] | 0.0f), true);
  } else if (t == "motorTest") {
    robot_.motorTest(o["i"] | 0, o["p"] | 0.0f, true);
  } else if (t == "getConfig") {
    return configJson();
  } else if (t == "setConfig") {
    Config next = cfg_;
    configFromJson(o["cfg"], next);
    bool hwSame = hardwareEqual(next, cfg_);
    bool save = (o["save"] | false) || !hwSame;
    cfg_ = next;
    if (hwSame) robot_.applyConfig();
    bool saved = save && save_ ? save_(cfg_) : false;
    JsonDocument r;
    r["t"] = "saved";
    r["saved"] = saved;
    r["reboot"] = !hwSame;
    std::string out;
    serializeJson(r, out);
    if (!hwSame && saved && reboot_) {
      if (send_) send_(out);
      reboot_();
    }
    return out;
  } else if (t == "resetConfig") {
    cfg_ = Config();
    if (save_) save_(cfg_);
    if (reboot_) reboot_();
  } else if (t == "reboot") {
    if (reboot_) reboot_();
  } else if (t == "setPose") {
    robot_.setPose(Pose(o["x"] | 0.0f, o["y"] | 0.0f, deg2rad(o["h"] | 0.0f)));
  } else if (t == "hold") {
    robot_.hold(Pose(o["x"] | cur.x, o["y"] | cur.y, deg2rad(o["h"] | rad2deg(cur.heading))));
  } else if (t == "turn") {
    robot_.turnTo(deg2rad(o["h"] | 0.0f));
  } else if (t == "goto") {
    Vec2 to(o["x"] | cur.x, o["y"] | cur.y);
    robot_.goTo(to, o["h"].is<float>(), deg2rad(o["h"] | 0.0f), o["rev"] | false);
  } else if (t == "path") {
    Path p;
    if (!pathFromJson(o, p)) return simple("error", "msg", "path is empty");
    robot_.follow(p, o["holdEnd"] | cfg_.fs.holdEnd);
  } else if (t == "step") {
    Params params;
    for (JsonPairConst kv : o["params"].as<JsonObjectConst>()) params[kv.key().c_str()] = kv.value().as<float>();
    std::string err;
    if (!robot_.startStep(o["name"] | "", params, err)) return simple("error", "msg", err.c_str());
  } else if (t == "stepStop") {
    robot_.userStopStep();
  } else if (t == "ping") {
    return simple("pong");
  } else {
    return simple("error", "msg", "unknown command");
  }
  return "";
}

void Protocol::onLog(const char* msg) {
  JsonDocument d;
  d["t"] = "log";
  d["msg"] = msg;
  broadcast(d);
}

void Protocol::onStepDone(const StepResult& r) {
  JsonDocument d;
  d["t"] = "stepDone";
  d["step"] = r.step;
  d["ok"] = r.ok;
  d["msg"] = r.message;
  JsonObject v = d["values"].to<JsonObject>();
  for (auto& kv : r.values) v[kv.first] = kv.second;
  broadcast(d);
}

}  // namespace bp
