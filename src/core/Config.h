// Barkhan's Pathing - robot configuration. Everything here is edited from the
// robot's web page and saved to flash. Units: meters, seconds, radians.
#pragma once
#include <cmath>
#include <cstdint>
#include <string>

namespace bp {

enum class DriveType : uint8_t { Tank2 = 0, Tank4 = 1, Mecanum = 2 };

// How a motor driver is wired.
enum class DriverType : uint8_t {
  PwmDir = 0,    // pinPwm = speed, pinA = direction            (Cytron MD10C, DRV8871 boards)
  EnIn1In2 = 1,  // pinPwm = EN, pinA = IN1, pinB = IN2         (TB6612FNG, L298N with EN wired, L293D)
  DualPwm = 2,   // pinA = IN1 (PWM), pinB = IN2 (PWM)          (DRV8833, BTS7960, MX1508, L298N w/ jumper)
};

enum class LocalizerType : uint8_t {
  DriveEncoders = 0,  // encoders on the drive motors (tank)
  TwoWheelImu = 1,    // forward pod + strafe pod + IMU
  ThreeWheel = 2,     // left pod + right pod + strafe pod
  ThreeWheelImu = 3,  // three pods, heading from IMU
};

enum class ImuType : uint8_t { None = 0, BNO055 = 1, MPU6050 = 2 };

struct MotorConfig {
  DriverType driver = DriverType::EnIn1In2;
  int pinPwm = -1, pinA = -1, pinB = -1;
  bool inverted = false;
};

struct EncoderPins {
  int pinA = -1, pinB = -1;  // pinB = -1: single channel
};

struct WifiConfig {
  uint8_t mode = 0;  // 0 = own network (AP), 1 = join existing WiFi
  std::string ssid, password;
  std::string apSsid = "BarkhanPath";
  std::string apPassword = "pathing123";
  std::string hostname = "barkhanpath";
};

// Pedro Pathing 3 "ForesightConfig", in meters. 0 for a constraint = none.
struct ForesightConfig {
  // heading
  float headingP = 1.0f, headingI = 0, headingD = 0, headingKS = 0;
  // translational: primary kP above the threshold, secondary below (Pedro: 2.5 in)
  float fwdTransPrimary = 6.0f, fwdTransSecondary = 4.0f;
  float strafeTransPrimary = 8.0f, strafeTransSecondary = 5.0f;
  float transThreshold = 0.0635f;
  // drive feedforward (power per m/s)
  float coastKV = 1.0f, brakeKV = 0.85f;
  // measured robot limits
  float maxFwdVel = 1.0f, maxStrafeVel = 0.8f;
  float natFwdDecel = 2.0f, natStrafeDecel = 2.5f;
  // braking distance = linear * v + quadratic * v*|v|
  float linBrakeFwd = 0.02f, linBrakeStrafe = 0.02f;
  float quadBrakeFwd = 0.25f, quadBrakeStrafe = 0.2f;
  float headBrakeLin = 0.05f, headBrakeQuad = 0.03f;
  // behaviour
  float holdTransScale = 0.45f, holdHeadScale = 0.35f;
  float maxBrakingPower = 0.2f;
  float maxAccel = 0, maxVel = 0, maxDecel = 0, maxPathSpeed = 0, maxDecelScale = 0;
  float brakeAggression = 1.0f, coastDownToVelocity = 0;
  float headingDeviationTol = 0.19635f;      // 11.25 deg
  float translationalDeviationTol = 0.0635f; // 2.5 in
  float headingDriveRatio = 0.5f;
  bool brakeAtEnd = true, pathSkip = true, cosineScale = false, holdEnd = true;
  float minCorrectionDist = 0.0005f;
  float parametricT = 0.025f, headingConstraint = 0.007f;
  float translationalConstraint = 0.0025f, velocityConstraint = 0.0025f, timeoutMs = 100;
  // tank only: how strongly sideways error turns the robot back to the path (rad per m)
  float tankSteerGain = 6.0f;
  // tank only: L1 guidance follower instead of Foresight (see L1.h)
  bool useL1 = false;
  float l1Distance = 0.3f;    // look-ahead L1 (m). Keep under 2x the tightest curve radius
  float l1BrakeDecel = 0;     // braking deceleration for the speed profile (m/s^2), 0 = natFwdDecel
  float l1SpeedKP = 1.0f;     // power per m/s of speed error
  float l1TurnKP = 1.0f;      // power per rad/s of turn-rate error
  float l1MinSpeed = 0.05f;   // m/s, keeps the robot creeping to the end
};

struct LocalizerConfig {
  LocalizerType type = LocalizerType::DriveEncoders;
  // tank: left, right | two-wheel: forward pod, strafe pod | three-wheel: left, right, strafe
  EncoderPins enc[3];
  float ticksPerMeter[3] = {6464, 6464, 6464};  // signed: negative = reversed
  float fwdPodY = 0, strafePodX = 0;            // two-wheel offsets (m), y left / x forward
  float leftPodY = 0.1f, rightPodY = -0.1f;     // three-wheel
  float trackWidth = 0.2f;                      // drive encoders without IMU
  float velFilter = 0.6f;                       // 0..1 weight of newest velocity sample
};

struct ImuConfig {
  ImuType type = ImuType::None;
  int sda = 21, scl = 22;
  bool inverted = false;  // set when CCW turning reads negative
};

struct Config {
  DriveType drive = DriveType::Tank2;
  // tank: 0 left, 1 right, 2 left rear, 3 right rear | mecanum: 0 FL, 1 FR, 2 BL, 3 BR
  MotorConfig motors[4];
  uint32_t pwmFreq = 20000;
  bool slowDecay = true;  // brake between PWM pulses (needed for Foresight braking)
  LocalizerConfig loc;
  ImuConfig imu;
  ForesightConfig fs;
  WifiConfig wifi;
  float maxPower = 1.0f;

  Config() {
    motors[0] = {DriverType::EnIn1In2, 25, 26, 27, false};
    motors[1] = {DriverType::EnIn1In2, 33, 32, 4, false};
    motors[2] = {DriverType::EnIn1In2, 13, 14, 15, false};
    motors[3] = {DriverType::EnIn1In2, 5, 16, 17, false};
    loc.enc[0] = {18, 19};
    loc.enc[1] = {34, 35};
    loc.enc[2] = {36, 39};
  }
  bool mecanum() const { return drive == DriveType::Mecanum; }
  int motorCount() const { return drive == DriveType::Tank2 ? 2 : 4; }
  int encoderCount() const {
    return (loc.type == LocalizerType::ThreeWheel || loc.type == LocalizerType::ThreeWheelImu) ? 3 : 2;
  }
  bool usesImu() const {
    return imu.type != ImuType::None &&
           (loc.type != LocalizerType::ThreeWheel);
  }
};

// Visit every tunable number with a JSON key (used for JSON both ways).
template <typename F>
void visitNumbers(Config& c, F f) {
  ForesightConfig& s = c.fs;
  f("headingP", s.headingP); f("headingI", s.headingI); f("headingD", s.headingD); f("headingKS", s.headingKS);
  f("fwdTransPrimary", s.fwdTransPrimary); f("fwdTransSecondary", s.fwdTransSecondary);
  f("strafeTransPrimary", s.strafeTransPrimary); f("strafeTransSecondary", s.strafeTransSecondary);
  f("transThreshold", s.transThreshold);
  f("coastKV", s.coastKV); f("brakeKV", s.brakeKV);
  f("maxFwdVel", s.maxFwdVel); f("maxStrafeVel", s.maxStrafeVel);
  f("natFwdDecel", s.natFwdDecel); f("natStrafeDecel", s.natStrafeDecel);
  f("linBrakeFwd", s.linBrakeFwd); f("linBrakeStrafe", s.linBrakeStrafe);
  f("quadBrakeFwd", s.quadBrakeFwd); f("quadBrakeStrafe", s.quadBrakeStrafe);
  f("headBrakeLin", s.headBrakeLin); f("headBrakeQuad", s.headBrakeQuad);
  f("holdTransScale", s.holdTransScale); f("holdHeadScale", s.holdHeadScale);
  f("maxBrakingPower", s.maxBrakingPower);
  f("maxAccel", s.maxAccel); f("maxVel", s.maxVel); f("maxDecel", s.maxDecel);
  f("maxPathSpeed", s.maxPathSpeed); f("maxDecelScale", s.maxDecelScale);
  f("brakeAggression", s.brakeAggression); f("coastDownToVelocity", s.coastDownToVelocity);
  f("headingDeviationTol", s.headingDeviationTol); f("translationalDeviationTol", s.translationalDeviationTol);
  f("headingDriveRatio", s.headingDriveRatio); f("minCorrectionDist", s.minCorrectionDist);
  f("parametricT", s.parametricT); f("headingConstraint", s.headingConstraint);
  f("translationalConstraint", s.translationalConstraint); f("velocityConstraint", s.velocityConstraint);
  f("timeoutMs", s.timeoutMs); f("tankSteerGain", s.tankSteerGain);
  f("l1Distance", s.l1Distance); f("l1BrakeDecel", s.l1BrakeDecel);
  f("l1SpeedKP", s.l1SpeedKP); f("l1TurnKP", s.l1TurnKP); f("l1MinSpeed", s.l1MinSpeed);
  LocalizerConfig& l = c.loc;
  f("tpm0", l.ticksPerMeter[0]); f("tpm1", l.ticksPerMeter[1]); f("tpm2", l.ticksPerMeter[2]);
  f("fwdPodY", l.fwdPodY); f("strafePodX", l.strafePodX);
  f("leftPodY", l.leftPodY); f("rightPodY", l.rightPodY);
  f("trackWidth", l.trackWidth); f("velFilter", l.velFilter);
  f("maxPower", c.maxPower);
}

template <typename F>
void visitFlags(Config& c, F f) {
  f("brakeAtEnd", c.fs.brakeAtEnd); f("pathSkip", c.fs.pathSkip);
  f("cosineScale", c.fs.cosineScale); f("holdEnd", c.fs.holdEnd); f("useL1", c.fs.useL1);
  f("imuInverted", c.imu.inverted); f("slowDecay", c.slowDecay);
}

}  // namespace bp
