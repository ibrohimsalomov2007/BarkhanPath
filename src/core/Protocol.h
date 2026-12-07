// Barkhan's Pathing - JSON protocol between the robot and the tuning web page.
#pragma once
#include <ArduinoJson.h>

#include <functional>
#include <string>

#include "Config.h"
#include "Robot.h"

namespace bp {

void configToJson(const Config& cfg, JsonObject out);
void configFromJson(JsonObjectConst in, Config& cfg);  // merges keys that are present
bool hardwareEqual(const Config& a, const Config& b);
// Build a path from the page's JSON: {"segs":[{"pts":[[x,y],...]},...],"heading":{...}}
bool pathFromJson(JsonObjectConst in, Path& out);

class Protocol : public RobotEvents {
 public:
  using Sender = std::function<void(const std::string&)>;
  using Saver = std::function<bool(const Config&)>;
  using Action = std::function<void()>;

  Protocol(Robot& robot, Config& cfg) : robot_(robot), cfg_(cfg) {}
  void setBroadcast(Sender s) { send_ = s; }
  void setSaver(Saver s) { save_ = s; }
  void setRebooter(Action a) { reboot_ = a; }
  void setBoardInfo(const std::string& board, const std::string& platform) { board_ = board; platform_ = platform; }

  std::string handle(const std::string& msg);  // reply for the sender (may be empty)
  std::string telemetryJson() const;
  std::string configJson() const;

  void onLog(const char* msg) override;
  void onStepDone(const StepResult& r) override;

 private:
  void broadcast(JsonDocument& doc);
  Robot& robot_;
  Config& cfg_;
  Sender send_;
  Saver save_;
  Action reboot_;
  std::string board_ = "unknown", platform_;
};

}  // namespace bp
