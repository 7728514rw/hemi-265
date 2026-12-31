// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
#pragma once
#include <algorithm>
#include <cmath>

struct Vec2 { float x = 0, y = 0; };
inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, float s) { return {a.x * s, a.y * s}; }
inline float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline float len(Vec2 a) { return std::sqrt(dot(a, a)); }
inline Vec2 norm(Vec2 a) { float l = len(a); return l > 1e-9f ? a * (1 / l) : Vec2{1, 0}; }

struct Vec3 { float x = 0, y = 0, z = 0; };
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float len(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 norm(Vec3 a) { float l = len(a); return l > 1e-12f ? a * (1 / l) : Vec3{0, 1, 0}; }
inline Vec3 lerp(Vec3 a, Vec3 b, float t) { return a + (b - a) * t; }
inline float lerp(float a, float b, float t) { return a + (b - a) * t; }
inline float clampf(float x, float a, float b) { return std::min(std::max(x, a), b); }
inline float smoothstepf(float a, float b, float x) { x = clampf((x - a) / (b - a), 0, 1); return x * x * (3 - 2 * x); }

struct Vec4 { float x = 0, y = 0, z = 0, w = 0; };

struct Mat4 {                       // column major, as Metal wants it
  float m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  Vec3 col(int i) const { return {m[i * 4], m[i * 4 + 1], m[i * 4 + 2]}; }
};
inline Mat4 operator*(const Mat4& a, const Mat4& b) {
  Mat4 r;
  for (int c = 0; c < 4; c++)
    for (int i = 0; i < 4; i++) {
      float s = 0;
      for (int k = 0; k < 4; k++) s += a.m[k * 4 + i] * b.m[c * 4 + k];
      r.m[c * 4 + i] = s;
    }
  return r;
}
inline Vec3 mulP(const Mat4& a, Vec3 p) {
  return {a.m[0] * p.x + a.m[4] * p.y + a.m[8] * p.z + a.m[12], a.m[1] * p.x + a.m[5] * p.y + a.m[9] * p.z + a.m[13],
          a.m[2] * p.x + a.m[6] * p.y + a.m[10] * p.z + a.m[14]};
}
inline Vec3 mulD(const Mat4& a, Vec3 p) { return a.col(0) * p.x + a.col(1) * p.y + a.col(2) * p.z; }
inline Mat4 basis(Vec3 x, Vec3 y, Vec3 z, Vec3 o) {
  Mat4 r;
  r.m[0] = x.x; r.m[1] = x.y; r.m[2] = x.z; r.m[4] = y.x; r.m[5] = y.y; r.m[6] = y.z;
  r.m[8] = z.x; r.m[9] = z.y; r.m[10] = z.z; r.m[12] = o.x; r.m[13] = o.y; r.m[14] = o.z;
  return r;
}
inline Mat4 T(Vec3 t) { return basis({1, 0, 0}, {0, 1, 0}, {0, 0, 1}, t); }
inline Mat4 T(float x, float y, float z) { return T(Vec3{x, y, z}); }
inline Mat4 S(float x, float y, float z) { return basis({x, 0, 0}, {0, y, 0}, {0, 0, z}, {}); }
inline Mat4 RX(float a) { float c = std::cos(a), s = std::sin(a); return basis({1, 0, 0}, {0, c, s}, {0, -s, c}, {}); }
inline Mat4 RY(float a) { float c = std::cos(a), s = std::sin(a); return basis({c, 0, -s}, {0, 1, 0}, {s, 0, c}, {}); }
inline Mat4 RZ(float a) { float c = std::cos(a), s = std::sin(a); return basis({c, s, 0}, {-s, c, 0}, {0, 0, 1}, {}); }
// Puts something built along +Y at `o`, pointing along `dir`.
inline Mat4 aim(Vec3 o, Vec3 dir) {
  Vec3 y = norm(dir), h = std::fabs(y.x) > 0.9f ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
  Vec3 z = norm(cross(h, y)), x = cross(y, z);
  return basis(x, y, z, o);
}
inline Mat4 rigidInverse(const Mat4& a) {
  Vec3 x = a.col(0), y = a.col(1), z = a.col(2), o = a.col(3);
  return basis({x.x, y.x, z.x}, {x.y, y.y, z.y}, {x.z, y.z, z.z}, {-dot(x, o), -dot(y, o), -dot(z, o)});
}
inline Mat4 perspective(float fovY, float aspect, float n, float f) {
  float t = 1 / std::tan(fovY / 2);
  Mat4 r;
  for (float& v : r.m) v = 0;
  r.m[0] = t / aspect; r.m[5] = t; r.m[10] = f / (n - f); r.m[11] = -1; r.m[14] = n * f / (n - f);
  return r;
}
inline Mat4 ortho(float w, float h, float n, float f) {
  Mat4 r;
  r.m[0] = 2 / w; r.m[5] = 2 / h; r.m[10] = 1 / (n - f); r.m[14] = n / (n - f);
  return r;
}
inline Mat4 lookAt(Vec3 eye, Vec3 at, Vec3 up) {
  Vec3 z = norm(eye - at), x = norm(cross(up, z)), y = cross(z, x);
  return basis({x.x, y.x, z.x}, {x.y, y.y, z.y}, {x.z, y.z, z.z}, {-dot(x, eye), -dot(y, eye), -dot(z, eye)});
}
constexpr float kPiF = 3.14159265f;
inline float rad(float d) { return d * kPiF / 180; }
