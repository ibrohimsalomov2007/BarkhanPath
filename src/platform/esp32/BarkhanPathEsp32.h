// Barkhan's Pathing - main class for ESP32 boards.
#pragma once
#if defined(ESP32)
#include <Arduino.h>

#include "../../core/Config.h"
#include "../../core/Drivetrain.h"
#include "../../core/Localizer.h"
#include "../../core/Path.h"
#include "../../core/Protocol.h"
#include "../../core/Robot.h"
#include "Esp32Encoder.h"
#include "Esp32Imu.h"
#include "Esp32Motor.h"

class BarkhanPath {
 public:
  BarkhanPath();
  ~BarkhanPath();

  // Settings used until you save settings from the web page (call before begin()).
  bp::Config& defaults() { return cfg_; }

  // Loads saved settings, starts motors, encoders, IMU, WiFi and the web page.
  bool begin(bool startWifi = true);
  // Call every loop(). Don't use long delay() calls while the robot moves.
  void update();

  // ---- autonomous (meters, degrees) ----
  void follow(const bp::Path& path, bool holdEnd = true) { robot_.follow(path, holdEnd); }
  void hold(float x, float y, float headingDeg) { robot_.hold(bp::Pose(x, y, bp::deg2rad(headingDeg))); }
  void turnTo(float headingDeg) { robot_.turnTo(bp::deg2rad(headingDeg)); }
  void goTo(float x, float y) { robot_.goTo({x, y}); }
  void goTo(float x, float y, float headingDeg) { robot_.goTo({x, y}, true, bp::deg2rad(headingDeg)); }
  void goToReverse(float x, float y) { robot_.goTo({x, y}, false, 0, true); }  // tank: drive backwards
  void drive(float forward, float strafe, float turn) { robot_.manual(bp::DrivePowers(forward, strafe, turn)); }
  void stop() { robot_.stop(); }
  void setPose(float x, float y, float headingDeg) { robot_.setPose(bp::Pose(x, y, bp::deg2rad(headingDeg))); }
  bp::Pose pose() const { return robot_.pose(); }
  float x() const { return robot_.pose().x; }
  float y() const { return robot_.pose().y; }
  float headingDeg() const { return bp::rad2deg(robot_.pose().heading); }
  // true while following a path or settling into the end pose
  bool isBusy() const { return robot_.busy(); }
  // Keeps the robot running until the current move finishes. false on timeout (0 = none).
  bool waitUntilDone(uint32_t timeoutMs = 0);

  // ---- advanced ----
  bp::Robot& robot() { return robot_; }
  bp::Config& config() { return cfg_; }
  bool saveConfig();
  String address() const { return addr_; }  // e.g. "http://192.168.4.1"

 private:
  void startNetwork();
  void processMessages();
  bp::Config cfg_;
  bp::Esp32Motor motors_[4];
  bp::Esp32Encoder enc_[3];
  bp::Esp32Imu imu_;
  bp::Localizer loc_;
  bp::Drivetrain* dt_ = nullptr;
  bp::Robot robot_;
  bp::Protocol proto_;
  uint32_t lastTelMs_ = 0, lastCleanMs_ = 0, rebootAtMs_ = 0;
  bool netOn_ = false, singleL_ = false, singleR_ = false;
  String addr_;
};

#endif
