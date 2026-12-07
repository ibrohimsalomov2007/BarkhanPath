// Portions derived from Pedro Pathing, Copyright (c) 2026 Pedro Pathing, BSD-3-Clause.
#include "Path.h"

namespace bp {

// ------------------------------------------------------------------ Curve

Vec2 Curve::eval(const std::vector<Vec2>& P, float t) {
  // de Casteljau (stable for any degree)
  if (P.empty()) return {};
  Vec2 tmp[12];
  size_t n = P.size() < 12 ? P.size() : 12;
  for (size_t i = 0; i < n; ++i) tmp[i] = P[i];
  for (size_t k = 1; k < n; ++k)
    for (size_t i = 0; i < n - k; ++i) tmp[i] = tmp[i] * (1 - t) + tmp[i + 1] * t;
  return tmp[0];
}

Curve::Curve(const std::vector<Vec2>& cp) : pts_(cp) {
  if (pts_.size() > 12) pts_.resize(12);
  size_t n = pts_.size();
  if (n >= 2) {
    float deg = (float)(n - 1);
    for (size_t i = 0; i + 1 < n; ++i) d1_.push_back((pts_[i + 1] - pts_[i]) * deg);
  }
  if (d1_.size() >= 2) {
    float deg = (float)(d1_.size() - 1);
    for (size_t i = 0; i + 1 < d1_.size(); ++i) d2_.push_back((d1_[i + 1] - d1_[i]) * deg);
  }
  // arc length table (Simpson-refined sampling)
  table_[0] = 0;
  Vec2 prev = get(0);
  for (int i = 1; i <= kTable; ++i) {
    float acc = 0;
    Vec2 p0 = prev;
    for (int k = 1; k <= 4; ++k) {
      Vec2 p = get(((i - 1) + k / 4.0f) / kTable);
      acc += (p - p0).norm();
      p0 = p;
    }
    table_[i] = table_[i - 1] + acc;
    prev = p0;
  }
  length_ = table_[kTable];
}

Vec2 Curve::get(float t) const { return eval(pts_, clampf(t, 0, 1)); }
Vec2 Curve::derivative(float t) const { return d1_.empty() ? Vec2(1, 0) : eval(d1_, clampf(t, 0, 1)); }
Vec2 Curve::secondDerivative(float t) const { return d2_.empty() ? Vec2(0, 0) : eval(d2_, clampf(t, 0, 1)); }

float Curve::curvature(float t) const {
  Vec2 d = derivative(t), dd = secondDerivative(t);
  float m = d.norm();
  if (m < 1e-9f) return 0;
  return d.cross(dd) / (m * m * m);
}

float Curve::completion(float t) const {
  if (length_ <= 0) return 0;
  t = clampf(t, 0, 1);
  float f = t * kTable;
  int i = (int)f;
  if (i >= kTable) return 1.0f;
  float s = table_[i] + (table_[i + 1] - table_[i]) * (f - i);
  return clampf(s / length_, 0, 1);
}

float Curve::parameter(float c) const {
  if (length_ <= 0) return clampf(c, 0, 1);
  float s = clampf(c, 0, 1) * length_;
  int i = 0;
  while (i < kTable && table_[i + 1] < s) ++i;
  if (i >= kTable) return 1.0f;
  float span = table_[i + 1] - table_[i];
  float f = span > 1e-9f ? (s - table_[i]) / span : 0;
  return (i + f) / kTable;
}

// Pedro's method: coarse search over t = 0, 0.1 .. 1 and the previous guess,
// then Newton iterations on |B(t) - p|^2.
float Curve::closestParameter(Vec2 p, float guess) const {
  float best = 0, bestD = 1e30f;
  for (int i = 0; i <= 11; ++i) {
    float t = i <= 10 ? i * 0.1f : clampf(guess, 0, 1);
    float d = (get(t) - p).norm2();
    if (d < bestD) { bestD = d; best = t; }
  }
  float t = best;
  for (int i = 0; i < 10; ++i) {
    Vec2 b = get(t), d1 = derivative(t), d2 = secondDerivative(t);
    Vec2 e = b - p;
    float f1 = 2 * e.dot(d1);
    float f2 = 2 * (d1.dot(d1) + e.dot(d2));
    float nt = clampf(t - f1 / (f2 + 1e-9f), 0, 1);
    if (f2 <= 0) nt = clampf(t - 0.05f * signf(f1), 0, 1);
    bool small = (get(nt) - b).norm() < 0.0005f;
    t = nt;
    if (small) break;
  }
  return t;
}

// ------------------------------------------------------------------ headings

static float ruleHeading(const HeadingRule& r, const Curve& c, float t, float n) {
  switch (r.mode) {
    case HeadingMode::Tangent: return c.tangent(t).angle();
    case HeadingMode::ReverseTangent: return wrapAngle(c.tangent(t).angle() + kPi);
    case HeadingMode::Constant: return wrapAngle(r.a);
    case HeadingMode::Linear: return wrapAngle(r.a + wrapAngle(r.b - r.a) * clampf(n, 0, 1));
    case HeadingMode::Facing: return (r.point - c.get(t)).angle();
  }
  return 0;
}

float PathSegment::headingAt(float t) const {
  float comp = c0 + (c1 - c0) * curve.completion(t);
  int k = 0;
  while (k + 1 < heading.count && comp > heading.until[k]) ++k;
  float lo = k == 0 ? 0.0f : heading.until[k - 1];
  float hi = heading.until[k];
  float n = hi - lo > 1e-6f ? (comp - lo) / (hi - lo) : 1.0f;
  return ruleHeading(heading.rule[k], curve, t, n);
}

// ------------------------------------------------------------------ Path

float Path::length() const {
  float L = 0;
  for (auto& s : segs_) L += s.curve.length();
  return L;
}

Path& Path::setHeading(const Heading& h) {
  float L = length(), acc = 0;
  for (auto& s : segs_) {
    s.heading = h;
    float len = s.curve.length();
    s.c0 = L > 0 ? acc / L : 0;
    acc += len;
    s.c1 = L > 0 ? acc / L : 1;
  }
  return *this;
}

Path& Path::piecewise(std::initializer_list<std::pair<float, HeadingRule>> pieces) {
  Heading h;
  h.count = 0;
  for (auto& p : pieces) {
    if (h.count >= 4) break;
    h.until[h.count] = clampf(p.first, 0, 1);
    h.rule[h.count] = p.second;
    h.count++;
  }
  if (h.count == 0) h = Heading();
  h.until[h.count - 1] = 1.0f;
  return setHeading(h);
}

Path& Path::then(const Path& next) {
  for (size_t i = 0; i < next.size(); ++i) segs_.push_back(next.segment(i));
  return *this;
}

Path line(Vec2 a, Vec2 b) {
  Path p;
  p.addSegment(Curve({a, b}));
  return p;
}

Path curve(const std::vector<Vec2>& pts) {
  Path p;
  if (pts.size() >= 2) p.addSegment(Curve(pts));
  return p;
}

Path curve(std::initializer_list<Vec2> pts) { return curve(std::vector<Vec2>(pts)); }

Path chain(std::initializer_list<Path> paths) {
  Path out;
  for (auto& p : paths) out.then(p);
  return out;
}

}  // namespace bp
