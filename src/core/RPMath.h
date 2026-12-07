// Barkhan's Pathing - portable math helpers (no Arduino dependency).
// Units: meters, seconds, radians (public robot API uses degrees).
#pragma once
#include <cmath>
#include <cstdint>

namespace bp {

constexpr float kPi = 3.14159265358979f;
constexpr float kTwoPi = 6.28318530717959f;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float signf(float v) { return v > 0 ? 1.0f : (v < 0 ? -1.0f : 0.0f); }
inline float deg2rad(float d) { return d * kPi / 180.0f; }
inline float rad2deg(float r) { return r * 180.0f / kPi; }

// Wrap an angle to (-pi, pi]
inline float wrapAngle(float a) {
  a = std::fmod(a + kPi, kTwoPi);
  if (a < 0) a += kTwoPi;
  return a - kPi;
}

struct Vec2 {
  float x = 0, y = 0;
  Vec2() = default;
  Vec2(float x_, float y_) : x(x_), y(y_) {}
  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator*(float s) const { return {x * s, y * s}; }
  Vec2 operator/(float s) const { return {x / s, y / s}; }
  float dot(const Vec2& o) const { return x * o.x + y * o.y; }
  float cross(const Vec2& o) const { return x * o.y - y * o.x; }
  float norm() const { return std::sqrt(x * x + y * y); }
  float norm2() const { return x * x + y * y; }
  float angle() const { return std::atan2(y, x); }
  Vec2 normalized() const {
    float n = norm();
    return n > 1e-9f ? Vec2(x / n, y / n) : Vec2(0, 0);
  }
  Vec2 rotated(float a) const {
    float c = std::cos(a), s = std::sin(a);
    return {c * x - s * y, s * x + c * y};
  }
  // project onto direction d (d need not be unit)
  Vec2 projectOnto(const Vec2& d) const {
    float n2 = d.norm2();
    return n2 > 1e-12f ? d * (dot(d) / n2) : Vec2(0, 0);
  }
  static Vec2 polar(float r, float a) { return {r * std::cos(a), r * std::sin(a)}; }
};

// Robot pose in field coordinates: x forward at start, y left, heading CCW.
struct Pose {
  float x = 0, y = 0, heading = 0;
  Pose() = default;
  Pose(float x_, float y_, float h_) : x(x_), y(y_), heading(h_) {}
  Vec2 pos() const { return {x, y}; }
  float distance(const Pose& o) const { return (pos() - o.pos()).norm(); }
};

// Velocity in the robot's own frame: vx forward, vy left, w CCW.
struct Twist {
  float vx = 0, vy = 0, w = 0;
  Twist() = default;
  Twist(float a, float b, float c) : vx(a), vy(b), w(c) {}
  Vec2 lin() const { return {vx, vy}; }
};

// Pose + velocity, as the follower sees the robot.
struct MotionState {
  Pose pose;
  Twist vel;    // field frame: vx, vy (m/s), w (rad/s)
  Twist twist;  // robot frame
};

// Field displacement for a robot-frame move (dx, dy, dTheta) starting at heading h,
// using the pose exponential (exact for constant curvature).
inline Vec2 poseExpDelta(float dx, float dy, float dTheta, float h) {
  float a, b;
  if (std::fabs(dTheta) < 1e-3f) {
    a = 1.0f - dTheta * dTheta / 6.0f;
    b = dTheta / 2.0f;
  } else {
    a = std::sin(dTheta) / dTheta;
    b = (1.0f - std::cos(dTheta)) / dTheta;
  }
  Vec2 local(a * dx - b * dy, b * dx + a * dy);
  return local.rotated(h);
}

}  // namespace bp
