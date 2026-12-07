// Runs the Barkhan's Pathing core against a simulated robot in real time.
// Reads web-page messages as JSON lines on stdin, writes robot messages as
// JSON lines on stdout. sim_bridge.py connects it to the web page so you can
// try the dashboard and the whole tuning procedure without a robot.
//
// The simulated hardware follows the Setup page: tank or mecanum, drive
// encoders / two pods + IMU / three pods. Extra command for the localizer
// tuners: {"t":"simPush","vx":0.25,"vy":0,"w":0,"sec":4} moves the robot "by hand".
#include <chrono>
#include <cstdio>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>

#include "../../src/core/Protocol.h"
#include "../../src/core/Robot.h"
#include "SimRobot.h"

using namespace bp;

struct World {
  sim::Robot s;
  Localizer loc;
  std::unique_ptr<Drivetrain> dt;
  Robot robot;
  void build(Config& cfg, Protocol& proto) {
    s = sim::Robot();
    s.mecanum = cfg.mecanum();
    LocalizerType lt = cfg.loc.type;
    if (lt == LocalizerType::DriveEncoders) {
      s.driveEncoders = true;
      s.k = 0.11;
      s.enc[0].tpm = s.enc[1].tpm = 1320 / (kPi * 0.065);
      s.enc[1].sign = -1;
    } else if (lt == LocalizerType::TwoWheelImu) {
      s.podY[0] = 0.07; s.podX[1] = -0.05; s.podAlongY[1] = true;
      s.enc[1].sign = -1;
    } else {
      s.podY[0] = 0.12; s.podY[1] = -0.11; s.podX[2] = -0.07;
      s.enc[0].sign = -1;
    }
    s.imu.sign = -1;
    IMotor* m[4] = {&s.m[0], &s.m[1], &s.m[2], &s.m[3]};
    if (cfg.mecanum()) dt.reset(new MecanumDrive(m[0], m[1], m[2], m[3]));
    else dt.reset(new TankDrive(m[0], m[1]));
    bool imu = cfg.usesImu();
    loc = Localizer();
    loc.configure(cfg.loc, &s.enc[0], &s.enc[1], &s.enc[2], imu ? &s.imu : nullptr, cfg.imu.inverted);
    robot = Robot();
    robot.begin(&cfg, dt.get(), &loc, m);
    robot.setEvents(&proto);
  }
};

int main() {
  Config cfg;
  cfg.drive = DriveType::Mecanum;
  cfg.loc.type = LocalizerType::TwoWheelImu;
  cfg.imu.type = ImuType::BNO055;
  World w;
  Protocol proto(w.robot, cfg);
  std::mutex outMx;
  auto out = [&](const std::string& s) {
    std::lock_guard<std::mutex> l(outMx);
    fputs(s.c_str(), stdout);
    fputc('\n', stdout);
    fflush(stdout);
  };
  bool reboot = false;
  proto.setBroadcast(out);
  proto.setSaver([](const Config&) { return true; });
  proto.setRebooter([&] { reboot = true; });
  proto.setBoardInfo("SIMULATOR", "PC simulation");
  w.build(cfg, proto);

  std::mutex inMx;
  std::queue<std::string> inbox;
  std::thread([&] {
    std::string line;
    while (std::getline(std::cin, line)) {
      std::lock_guard<std::mutex> l(inMx);
      inbox.push(line);
    }
    std::exit(0);
  }).detach();

  auto t0 = std::chrono::steady_clock::now();
  uint64_t simUs = 0, lastTel = 0, pushUntil = 0;
  while (true) {
    for (;;) {
      std::string m;
      {
        std::lock_guard<std::mutex> l(inMx);
        if (inbox.empty()) break;
        m = inbox.front();
        inbox.pop();
      }
      if (m.find("\"simPush\"") != std::string::npos) {
        JsonDocument d;
        deserializeJson(d, m);
        w.s.pushing = true;
        w.s.pushVx = d["vx"] | 0.0;
        w.s.pushVy = d["vy"] | 0.0;
        w.s.pushW = d["w"] | 0.0;
        pushUntil = simUs + (uint64_t)((d["sec"] | 1.0) * 1e6);
        continue;
      }
      std::string reply = proto.handle(m);
      if (!reply.empty()) out(reply);
      if (reboot) {
        reboot = false;
        w.build(cfg, proto);
        out(proto.configJson());
      }
    }
    uint64_t wall = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0).count();
    while (simUs + 1000 <= wall) {
      if (w.s.pushing && simUs >= pushUntil) { w.s.pushing = false; w.s.vx = w.s.vy = w.s.w = 0; }
      w.s.step(0.001);
      simUs += 1000;
      w.robot.update((uint32_t)simUs);
    }
    if (simUs - lastTel >= 50000) {
      lastTel = simUs;
      out(proto.telemetryJson());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}
