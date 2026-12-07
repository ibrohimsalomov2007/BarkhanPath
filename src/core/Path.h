// Barkhan's Pathing - paths: Bezier curves (any degree) and lines, chained,
// each with a heading interpolation. Modeled on Pedro Pathing 3's path API.
//
//   bp::Path p = bp::curve({{0,0}, {0.6,0}, {0.6,0.5}}).tangent();
//   bp::Path q = bp::line({0.6,0.5}, {1.2,0.5}).constant(90);   // degrees
//   robot.follow(bp::chain({p, q}));
//
// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing,
// BSD-3-Clause (see LICENSE-PEDRO in the library folder).
#pragma once
#include <initializer_list>
#include <vector>

#include "RPMath.h"

namespace bp {

class Curve {
 public:
  Curve() = default;
  explicit Curve(const std::vector<Vec2>& controlPoints);
  Vec2 get(float t) const;
  Vec2 derivative(float t) const;
  Vec2 secondDerivative(float t) const;
  Vec2 tangent(float t) const { return derivative(t).normalized(); }
  Vec2 leftNormal(float t) const {
    Vec2 d = tangent(t);
    return {-d.y, d.x};
  }
  float curvature(float t) const;
  float length() const { return length_; }
  float completion(float t) const;            // arc-length fraction 0..1
  float parameter(float completion) const;    // inverse of completion()
  float remainingDistance(float t) const { return (1.0f - completion(t)) * length_; }
  float closestParameter(Vec2 p, float guess) const;
  Vec2 start() const { return pts_.front(); }
  Vec2 end() const { return pts_.back(); }
  const std::vector<Vec2>& controlPoints() const { return pts_; }

 private:
  static Vec2 eval(const std::vector<Vec2>& P, float t);
  std::vector<Vec2> pts_, d1_, d2_;
  static const int kTable = 64;
  float table_[kTable + 1] = {0};  // arc length at t = i / kTable
  float length_ = 0;
};

enum class HeadingMode : uint8_t { Tangent = 0, ReverseTangent = 1, Constant = 2, Linear = 3, Facing = 4 };

struct HeadingRule {
  HeadingMode mode = HeadingMode::Tangent;
  float a = 0, b = 0;  // radians: Constant uses a, Linear goes a -> b
  Vec2 point;          // Facing
  static HeadingRule tangent() { return {}; }
  static HeadingRule reverseTangent() { HeadingRule r; r.mode = HeadingMode::ReverseTangent; return r; }
  static HeadingRule constant(float deg) { HeadingRule r; r.mode = HeadingMode::Constant; r.a = deg2rad(deg); return r; }
  static HeadingRule linear(float fromDeg, float toDeg) {
    HeadingRule r; r.mode = HeadingMode::Linear; r.a = deg2rad(fromDeg); r.b = deg2rad(toDeg); return r;
  }
  static HeadingRule facing(Vec2 p) { HeadingRule r; r.mode = HeadingMode::Facing; r.point = p; return r; }
  bool geometric() const {
    return mode == HeadingMode::Tangent || mode == HeadingMode::ReverseTangent || mode == HeadingMode::Facing;
  }
};

// A heading made of up to 4 pieces: piece i is used until path completion `until[i]`.
struct Heading {
  uint8_t count = 1;
  float until[4] = {1, 1, 1, 1};
  HeadingRule rule[4];
  Heading() = default;
  Heading(const HeadingRule& r) { rule[0] = r; }  // NOLINT: implicit on purpose
};

struct PathSegment {
  Curve curve;
  Heading heading;
  float c0 = 0, c1 = 1;  // completion range of the heading this segment belongs to
  float headingAt(float t) const;
  Pose poseAt(float t) const { Vec2 p = curve.get(t); return {p.x, p.y, headingAt(t)}; }
};

class Path {
 public:
  Path() = default;
  // Heading for the whole path (all segments, measured along the whole path).
  Path& tangent() { return setHeading(HeadingRule::tangent()); }
  Path& reverseTangent() { return setHeading(HeadingRule::reverseTangent()); }  // drive backwards
  Path& constant(float deg) { return setHeading(HeadingRule::constant(deg)); }
  Path& linear(float fromDeg, float toDeg) { return setHeading(HeadingRule::linear(fromDeg, toDeg)); }
  Path& facing(Vec2 point) { return setHeading(HeadingRule::facing(point)); }
  // Piecewise: .piecewise({{0.5, HeadingRule::tangent()}, {1.0, HeadingRule::constant(0)}})
  Path& piecewise(std::initializer_list<std::pair<float, HeadingRule>> pieces);
  Path& setHeading(const Heading& h);

  Path& then(const Path& next);  // append, keeping next's own headings
  size_t size() const { return segs_.size(); }
  bool empty() const { return segs_.empty(); }
  const PathSegment& segment(size_t i) const { return segs_[i]; }
  float length() const;
  Pose endPose() const { return segs_.empty() ? Pose() : segs_.back().poseAt(1.0f); }

  // used by line()/curve()
  void addSegment(const Curve& c) { PathSegment s; s.curve = c; segs_.push_back(s); }

 private:
  std::vector<PathSegment> segs_;
};

// Build paths. Points in meters.
Path line(Vec2 a, Vec2 b);
Path curve(std::initializer_list<Vec2> controlPoints);  // 3+ points: Bezier curve
Path curve(const std::vector<Vec2>& controlPoints);
Path chain(std::initializer_list<Path> paths);

}  // namespace bp
