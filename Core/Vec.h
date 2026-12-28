#pragma once
#include <algorithm>
#include <cmath>
namespace irag {
struct Vec3 {
  float x = 0, y = 0, z = 0;
  Vec3() = default;
  Vec3(float a, float b, float c) : x(a), y(b), z(c) {}
  Vec3 operator+(Vec3 o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(Vec3 o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator-() const { return {-x, -y, -z}; }
  Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  Vec3 operator/(float s) const { return *this * (1.f / s); }
  Vec3& operator+=(Vec3 o) { x += o.x; y += o.y; z += o.z; return *this; }
  Vec3& operator-=(Vec3 o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
  Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
  float& operator[](int k) { return (&x)[k]; }
  float operator[](int k) const { return (&x)[k]; }
};
inline Vec3 operator*(float s, Vec3 v) { return v * s; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float len2(Vec3 a) { return dot(a, a); }
inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalize(Vec3 a) { float l = length(a); return l > 1e-12f ? a / l : Vec3(0, 1, 0); }
inline Vec3 lerp(Vec3 a, Vec3 b, float t) { return a + (b - a) * t; }
inline float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

// Column-major 3x3 matrix.
struct Mat3 {
  Vec3 c0{1, 0, 0}, c1{0, 1, 0}, c2{0, 0, 1};
  Mat3() = default;
  Mat3(Vec3 a, Vec3 b, Vec3 c) : c0(a), c1(b), c2(c) {}
  static Mat3 zero() { return {{}, {}, {}}; }
  static Mat3 diag(float d) { return {{d, 0, 0}, {0, d, 0}, {0, 0, d}}; }
  static Mat3 outer(Vec3 a, Vec3 b) { return {a * b.x, a * b.y, a * b.z}; }
  Vec3 operator*(Vec3 v) const { return c0 * v.x + c1 * v.y + c2 * v.z; }
  Mat3 operator*(const Mat3& m) const { return {(*this) * m.c0, (*this) * m.c1, (*this) * m.c2}; }
  Mat3 operator+(const Mat3& m) const { return {c0 + m.c0, c1 + m.c1, c2 + m.c2}; }
  Mat3 operator-(const Mat3& m) const { return {c0 - m.c0, c1 - m.c1, c2 - m.c2}; }
  Mat3 operator*(float s) const { return {c0 * s, c1 * s, c2 * s}; }
  Mat3 transpose() const { return {{c0.x, c1.x, c2.x}, {c0.y, c1.y, c2.y}, {c0.z, c1.z, c2.z}}; }
  float det() const { return dot(c0, cross(c1, c2)); }
  // Cofactor matrix = d(det)/dF.
  Mat3 cofactor() const { return {cross(c1, c2), cross(c2, c0), cross(c0, c1)}; }
  Mat3 inverse() const {
    float d = det();
    if (std::fabs(d) < 1e-20f) return zero();
    return cofactor().transpose() * (1.f / d);
  }
};
inline Mat3 skew(Vec3 v) { return {{0, v.z, -v.y}, {-v.z, 0, v.x}, {v.y, -v.x, 0}}; }

struct Quat {
  float x = 0, y = 0, z = 0, w = 1;
  Quat() = default;
  Quat(float a, float b, float c, float d) : x(a), y(b), z(c), w(d) {}
  Quat operator*(Quat b) const {
    return {w * b.x + x * b.w + y * b.z - z * b.y, w * b.y - x * b.z + y * b.w + z * b.x,
            w * b.z + x * b.y - y * b.x + z * b.w, w * b.w - x * b.x - y * b.y - z * b.z};
  }
  Quat conj() const { return {-x, -y, -z, w}; }
  void normalize() {
    float l = std::sqrt(x * x + y * y + z * z + w * w);
    x /= l; y /= l; z /= l; w /= l;
  }
  Vec3 rotate(Vec3 v) const {
    Vec3 u(x, y, z), t = 2.f * cross(u, v);
    return v + t * w + cross(u, t);
  }
  Vec3 invRotate(Vec3 v) const { return conj().rotate(v); }
  // q <- q + 1/2 [dtheta, 0] q
  void addRotation(Vec3 d) {
    Quat dq = Quat(d.x, d.y, d.z, 0) * *this;
    x += .5f * dq.x; y += .5f * dq.y; z += .5f * dq.z; w += .5f * dq.w;
    normalize();
  }
  // Logarithm map (rotation vector), shortest arc.
  Vec3 rotVec() const {
    float s = w < 0 ? -1.f : 1.f;
    Vec3 v(x * s, y * s, z * s);
    float n = length(v);
    if (n < 1e-8f) return v * 2.f;
    return v * (2.f * std::atan2(n, w * s) / n);
  }
  static Quat fromRotVec(Vec3 r) {
    float a = length(r);
    if (a < 1e-8f) return {r.x * .5f, r.y * .5f, r.z * .5f, 1};
    Vec3 v = r * (std::sin(a * .5f) / a);
    return {v.x, v.y, v.z, std::cos(a * .5f)};
  }
};
}  // namespace irag
