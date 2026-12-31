// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Shared by every engine: paints and metals, and the parts that only differ in size.
#pragma once
#include "engine_sim.hpp"
#include "model.hpp"
#include "text.hpp"

namespace kit {
inline const float D2R = kPiF / 180;
inline Material red{{0.43f, 0.016f, 0.008f}, 0, 0.20f, CastPaint, {0.60f, 0.60f, 0.61f}};
inline Material alloy{{0.74f, 0.74f, 0.75f}, 1, 0.42f, CastAlloy, {0.86f, 0.86f, 0.87f}};
inline Material alloyFine{{0.80f, 0.80f, 0.80f}, 1, 0.30f, Plain, {0.86f, 0.86f, 0.87f}};
inline Material polished{{0.90f, 0.90f, 0.90f}, 1, 0.13f, Polished, {0.86f, 0.86f, 0.87f}};
inline Material chrome{{0.93f, 0.93f, 0.94f}, 1, 0.045f, Plain, {0.8f, 0.8f, 0.8f}};
inline Material steel{{0.56f, 0.56f, 0.57f}, 1, 0.28f, Machined, {0.6f, 0.6f, 0.6f}};
inline Material forged{{0.33f, 0.33f, 0.35f}, 1, 0.46f, CastAlloy, {0.6f, 0.6f, 0.6f}};
inline Material journal{{0.78f, 0.78f, 0.79f}, 1, 0.12f, Plain, {0.6f, 0.6f, 0.6f}};
inline Material pistonM{{0.80f, 0.80f, 0.81f}, 1, 0.33f, Machined, {0.86f, 0.86f, 0.87f}};
inline Material brass{{0.80f, 0.56f, 0.20f}, 1, 0.24f, Plain, {0.8f, 0.6f, 0.3f}};
inline Material black{{0.012f, 0.012f, 0.013f}, 0, 0.34f, Plain, {0.03f, 0.03f, 0.03f}};
inline Material rubber{{0.018f, 0.018f, 0.018f}, 0, 0.72f, Rubber, {0.05f, 0.05f, 0.05f}};
inline Material extractor{{0.30f, 0.27f, 0.25f}, 1, 0.40f, CastAlloy, {0.5f, 0.5f, 0.5f}};
inline Material bareIron{{0.36f, 0.35f, 0.34f}, 1, 0.46f, CastAlloy, {0.6f, 0.6f, 0.6f}};
inline Material honed{{0.62f, 0.62f, 0.63f}, 1, 0.22f, Machined, {0.6f, 0.6f, 0.6f}};
inline Material zinc{{0.70f, 0.68f, 0.60f}, 1, 0.34f, Plain, {0.7f, 0.7f, 0.7f}};

struct Builder {
  Model m;
  std::vector<Part>& parts() { return m.parts; }
  Part& add(const char* name, const char* note, Material mat, const Soup& s, float crease = 38) {
    m.parts.push_back({});
    Part& p = m.parts.back();
    p.name = name; p.note = note; p.mat = mat;
    p.mesh = bake(s, crease);
    return p;
  }
  Part& moving(const char* name, const char* note, Material mat, const Soup& s, Move mv, int idx = 0, float crease = 38) {
    Part& p = add(name, note, mat, s, crease);
    p.move = mv; p.idx = idx; p.inside = true;
    return p;
  }
};

// Extrudes an outline along X but leaves out the edges that lie on height y.
inline Soup skin(const Poly& zy, float x0, float x1, std::vector<float> openAt) {
  Soup all = extrudeX(zy, x0, x1), r;
  for (size_t i = 0; i < all.p.size(); i += 3) {
    bool drop = false;
    for (float y : openAt) {
      Vec3 a = all.p[i], b = all.p[i + 1], c = all.p[i + 2];
      if (std::fabs(a.y - y) < 0.01f && std::fabs(b.y - y) < 0.01f && std::fabs(c.y - y) < 0.01f) drop = true;
    }
    if (!drop) r.tri(all.p[i], all.p[i + 1], all.p[i + 2]);
  }
  return r;
}
template <class F> Soup without(const Soup& s, F drop) {          // drops the triangles a test picks out
  Soup r;
  for (size_t i = 0; i < s.p.size(); i += 3) if (!drop(s.p[i], s.p[i + 1], s.p[i + 2])) r.tri(s.p[i], s.p[i + 1], s.p[i + 2]);
  return r;
}
inline Mat4 mm(Mat4 m) { m.m[12] *= 0.001f; m.m[13] *= 0.001f; m.m[14] *= 0.001f; return m; }
// Places a (z, y) outline at x, growing towards the back of the engine.
inline Mat4 facing(float x) { return basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {x, 0, 0}); }
inline Soup axle(float r, float x0, float x1, float bevel = 1, int seg = 40) { return cyl(r, x1 - x0, bevel, seg).on(aim({x0, 0, 0}, {1, 0, 0})); }

struct PistonSet { Soup body, rings, pin; };
inline PistonSet makePiston(float R, float crown, float skirt, float pinR, float dish) {
  const float k = R / 49.65f, r = R - 0.75f, g = R - 4.05f * k, s = R - 0.45f, c = crown;
  Poly p = {{0, c - dish}, {R * 0.64f, c - dish}, {R * 0.70f, c}, {r - 0.8f, c}, {r, c - 0.8f}, {r, c - 6.4f}, {g, c - 6.4f}, {g, c - 8.6f}, {r, c - 8.6f},
            {r, c - 13.4f}, {g, c - 13.4f}, {g, c - 15.6f}, {r, c - 15.6f}, {r, c - 19.6f}, {g, c - 19.6f}, {g, c - 23.4f}, {r, c - 23.4f}, {s, c - 28}, {s, -skirt},
            {s - 2.2f, -skirt - 1}, {s - 5, -skirt - 1}, {s - 5, c - 25}, {s - 9, c - 13 - dish}, {0, c - 10 - dish}};
  PistonSet o;
  Soup all = lathe(p, 64).orient();
  o.body = without(all, [&](Vec3 a, Vec3 b, Vec3 d) { Vec3 m = (a + b + d) * (1 / 3.f); return m.y < c - 28 && std::fabs(m.x) > R * 0.69f; });
  for (float d : {1.f, -1.f}) o.body.add(ringCyl(pinR * 1.65f, pinR + 0.2f, 25 * k, 1).on(aim({d > 0 ? 14 * k : -39 * k, 0, 0}, {1, 0, 0})));
  for (float d : {-1.f, 1.f}) o.body.add(box({d * 27 * k, (c - 10 - dish) / 2 + 2, 0}, {18 * k, c - 10 - dish, 28 * k}, 3));
  for (float y : {8.5f, 15.5f}) o.rings.add(ringCyl(R - 0.12f, g, 2, 0.2f, 64).on(T(0, c - y, 0)));
  for (float y : {23.2f, 20.8f}) o.rings.add(ringCyl(R - 0.2f, g, 1.1f, 0.2f, 64).on(T(0, c - y, 0)));
  o.pin = ringCyl(pinR, pinR * 0.6f, 78 * k, 1).on(aim({-39 * k, 0, 0}, {1, 0, 0}));
  return o;
}
// Pin at the origin, crank end hanging L below. pinR and jr are the two holes, wide the thickness at the crank.
inline Soup makeRod(float L, float pinR, float jr, float wide) {
  Poly beam;
  const float so = pinR * 1.62f, bo = jr + 8.5f;
  auto arc = [&](Vec2 c, float r, float a0, float a1, int n) { for (int k = 0; k <= n; k++) { float a = (a0 + (a1 - a0) * k / n) * D2R; beam.push_back({c.x + r * std::cos(a), c.y + r * std::sin(a)}); } };
  arc({0, 0}, so, -50, 230, 18);
  beam.push_back({-so * 0.58f, -so * 1.4f}); beam.push_back({-so * 0.74f, -L + bo * 1.6f}); beam.push_back({-so * 1.15f, -L + bo * 0.98f});
  arc({0, -L}, bo, 118, 422, 26);
  beam.push_back({so * 1.15f, -L + bo * 0.98f}); beam.push_back({so * 0.74f, -L + bo * 1.6f}); beam.push_back({so * 0.58f, -so * 1.4f});
  const float t = wide * 0.46f;
  Soup rod = extrude(beam, t, 1.4f).on(T(0, 0, -t / 2));
  for (float s : {-1.f, 1.f}) {
    Poly e = {{s * so * 0.58f, -so * 1.1f}, {s * so * 0.74f, -L + bo * 1.6f}, {s * so * 1.02f, -L + bo * 1.08f}, {s * so * 0.68f, -L + bo * 1.04f}, {s * so * 0.42f, -L + bo * 1.6f}, {s * so * 0.33f, -so * 1.1f}};
    rod.add(extrude(e, wide * 0.86f, 1.3f).on(T(0, 0, -wide * 0.43f)));
    rod.add(box({s * (jr + 9.5f), -L + 1, 0}, {14, 37, wide * 0.74f}, 3));
    rod.add(bolt(11, 8).on(aim({s * (jr + 10.5f), -L - 17, 0}, {0, -1, 0})));
  }
  rod.add(ringCyl(bo, jr + 0.4f, wide, 1.2f, 48).on(aim({0, -L, -wide / 2}, {0, 0, 1})));
  rod.add(ringCyl(so, pinR + 0.2f, wide, 1.2f, 40).on(aim({0, 0, -wide / 2}, {0, 0, 1})));
  return rod.on(RY(kPiF / 2));
}
// One side of a crank throw: pin at +Y, balance weight below. An outline, (z, y).
inline Poly crankWeb(float thr, float pinR, float R) {
  Poly w;
  for (int k = 0; k <= 14; k++) { float a = kPiF * k / 14; w.push_back({pinR * std::cos(a), thr + pinR * std::sin(a)}); }
  w.push_back({-pinR - 8, 6}); w.push_back({-R * 0.9f, -R * 0.28f});
  for (int k = 0; k <= 12; k++) { float a = kPiF * (1.10f + 0.80f * k / 12); w.push_back({R * std::cos(a), R * std::sin(a)}); }
  w.push_back({R * 0.9f, -R * 0.28f}); w.push_back({pinR + 8, 6});
  return w;
}
inline Soup makeValve(float r, float stem, float length) {
  return lathe({{0, -1.5f}, {r - 2, -1.5f}, {r, 0}, {r, 1.4f}, {r - 2.4f, 4}, {r * 0.55f, 8.5f}, {r * 0.28f, 15}, {stem, 26}, {stem, length - 1}, {stem - 0.8f, length}, {0, length}}, 40);
}
// A cam lobe as an outline (z, y) pointing up; lift in millimetres at the lobe.
inline Poly camLobe(bool ex, float base, float ratio) {
  Poly l;
  const double peak = ex ? sim::kExPeak : sim::kInPeak;
  for (int k = 0; k < 90; k++) {
    double a = 2 * kPiF * k / 90, crank = a * 2 / D2R;
    if (crank > 360) crank -= 720;
    float r = base + (float)sim::valveLift(peak + crank, !ex) * 1000 / ratio;
    l.push_back({r * (float)std::sin(a), r * (float)std::cos(a)});
  }
  return l;
}
inline Soup roller(const Poly& radiusHeight, Vec3 at, int seg = 56) { return lathe(radiusHeight, seg).on(aim(at, {1, 0, 0})); }

// Belt or chain round a set of wheels, anticlockwise in (z, y). A negative radius
// means it runs over that wheel with its back.
inline std::vector<BeltPoint> loopPath(const std::vector<Pulley>& P, int arcSeg) {
  int n = (int)P.size();
  std::vector<Vec2> nrm(n);
  for (int i = 0; i < n; i++) {
    const Pulley &a = P[i], &b = P[(i + 1) % n];
    Vec2 d = b.c - a.c;
    float D = len(d), cb = (a.r - b.r) / D, sb = std::sqrt(std::max(0.f, 1 - cb * cb));
    d = d * (1 / D);
    nrm[i] = d * cb + Vec2{d.y, -d.x} * sb;
  }
  std::vector<BeltPoint> o;
  for (int i = 0; i < n; i++) {
    Vec2 in = nrm[(i + n - 1) % n], ou = nrm[i];
    float a0 = std::atan2(in.y, in.x), da = std::atan2(ou.y, ou.x) - a0;
    if (P[i].r > 0) while (da < 0) da += 2 * kPiF; else while (da > 0) da -= 2 * kPiF;
    if (da > 2 * kPiF) da -= 2 * kPiF;
    if (da < -2 * kPiF) da += 2 * kPiF;
    for (int k = 0; k <= arcSeg; k++) {
      float a = a0 + da * k / arcSeg;
      Vec2 m{std::cos(a), std::sin(a)};
      o.push_back({P[i].c + m * P[i].r, m, 0});
    }
  }
  float s = 0;
  for (size_t i = 0; i < o.size(); i++) { if (i) s += len(o[i].p - o[i - 1].p); o[i].s = s; }
  return o;
}
inline Soup beltSoup(const std::vector<BeltPoint>& bp, float x, float half, float up, float down) {
  std::vector<Path> rg;
  for (auto& q : bp) {
    auto P = [&](float dx, float r) { Vec2 v = q.p + q.n * r; return Vec3{x + dx, v.y, v.x}; };
    rg.push_back({P(-half, up), P(half, up), P(half * (down > 4 ? 0.6f : 1), -down), P(-half * (down > 4 ? 0.6f : 1), -down)});
  }
  return loft(rg, false, false, true);
}
inline void chainOn(Builder& B, const std::vector<BeltPoint>& path, float link, int rows, const char* note) {
  B.m.chain = path;
  B.m.chainLen = path.back().s + len(path.front().p - path.back().p);
  B.m.links = (int)std::lround(B.m.chainLen / link / 2) * 2;
  const float pitch = B.m.chainLen / B.m.links;
  Poly lp = roundCorners({{-pitch * 0.62f, -3.4f}, {pitch * 0.62f, -3.4f}, {pitch * 0.62f, 3.4f}, {-pitch * 0.62f, 3.4f}}, 3.3f, 4);
  Soup s;
  for (int r = 0; r <= rows; r++) s.add(extrude(lp, 1.6f).on(T(0, 0, (r - rows / 2.f) * 10 - 0.8f)));
  s.add(cyl(2.9f, rows * 10 + 3, 0.3f, 12).on(aim({-pitch / 2, 0, -rows * 5.f - 1.5f}, {0, 0, 1})));
  for (int i = 0; i < B.m.links; i++) B.moving("Timing chain", note, i % 2 ? steel : forged, s, Move::Chain, i);
}
inline Mat4 chainAt(const Model& M, int idx, double thetaDeg, float crankR, float x) {
  double s = std::fmod(idx * (double)M.chainLen / M.links + thetaDeg * sim::kPi / 180 * crankR, (double)M.chainLen);
  const auto& c = M.chain;
  size_t n = c.size(), i = 0;
  while (i + 1 < n && c[i + 1].s < s) i++;
  Vec2 a = c[i].p, b = i + 1 < n ? c[i + 1].p : c[0].p;
  float l = std::max(1e-4f, len(b - a)), f = clampf(((float)s - c[i].s) / l, 0, 1);
  Vec2 q = a + (b - a) * f, d = (b - a) * (1 / l);
  Vec3 xx{0, d.y, d.x}, z{1, 0, 0};
  return mm(basis(xx, cross(z, xx), z, {x, q.y, q.x}));
}

inline Soup steelBeam(Vec3 a, Vec3 b, float w = 32) {
  Vec3 d = b - a;
  return box({0, 0, 0}, {w, len(d), w}, 3).on(aim((a + b) * 0.5f, d));
}
inline Soup castor(Vec3 at) { return cyl(30, 24, 5, 32).on(aim(at - Vec3{0, 0, 12}, {0, 0, 1})); }
inline Soup castorFork(float x, float z) {
  Soup s = box({x, kFloorY + 48, z}, {52, 10, 40}, 2);
  s.add(box({x, kFloorY + 34, z + 17}, {20, 34, 4}, 1)); s.add(box({x, kFloorY + 34, z - 17}, {20, 34, 4}, 1));
  return s;
}

// Alternator: body, case bolts and the pulley, which turns about its own +Y.
struct AltSet { Soup body, band, pulley; };
inline AltSet makeAlternator(Vec3 at) {
  AltSet o;
  Mat4 aa = aim(at, {1, 0, 0});
  o.body.add(lathe({{0, -66}, {34, -66}, {52, -58}, {62, -46}, {64, -40}, {64, -16}, {60, -16}}, 56).on(aa));
  o.body.add(lathe({{60, 14}, {64, 14}, {64, 34}, {56, 46}, {34, 52}, {0, 52}}, 56).on(aa));
  for (int k = 0; k < 16; k++) o.body.add(box({0, 44, 48}, {9, 7, 26}, 2).on(aa * RY(k * 22.5f * D2R)));
  o.band = lathe({{58, -17}, {65, -17}, {65, 15}, {58, 15}}, 56).on(aa);
  for (int k = 0; k < 4; k++) o.band.add(cyl(3.4f, 92, 1, 10).on(aa * RY((k * 90 + 45) * D2R) * T(66, -48, 0)));
  Soup ap = lathe({{0, 56}, {38, 56}, {40, 58}, {33, 65}, {40, 72}, {38, 74}, {20, 74}, {18, 78}, {0, 78}}, 48);
  for (int k = 0; k < 10; k++) ap.add(box({46, 53, 0}, {30, 2.5f, 13}, 1).on(RY(k * 36 * D2R) * RX(0.5f)));
  ap.add(cyl(56, 2.5f, 0.6f, 48).on(T(0, 49.5f, 0))); ap.add(bolt(20, 9).on(T(0, 77, 0)));
  o.pulley = ap.on(aim({}, {1, 0, 0}));
  return o;
}

// Flat lettering. o is its bottom left corner, u runs along the words, v up them; tall in millimetres.
inline Soup flatText(const char* words, float tall, Vec3 o, Vec3 u, Vec3 v, bool centred = true) {
  int w = 0; const int h = 150;
  std::vector<uint8_t> px = letterMask(words, h, w);
  Soup s; const float k = tall / h;
  if (centred) o = o - u * (w * k / 2) - v * (tall / 2);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w;) {
      if (px[y * w + x] < 128) { x++; continue; }
      int e = x; while (e < w && px[y * w + e] >= 128) e++;
      float v1 = tall - y * k, v0 = v1 - k;
      s.quad(o + u * (x * k) + v * v0, o + u * (e * k) + v * v0, o + u * (e * k) + v * v1, o + u * (x * k) + v * v1);
      x = e;
    }
  return s;
}

// Each cylinder's gas, its spark, and the studio round the engine.
inline void gasAndSpark(Builder& B, float bore, const std::vector<std::vector<Vec3>>& sparks) {
  Material g; g.pattern = GasGlow;
  Material sp; sp.pattern = SparkGlow;
  for (int c = 0; c < sim::kCyl; c++) {
    B.moving("", "", g, cyl(bore - 1, 1, 0, 48), Move::Gas, c);
    Soup s;
    for (Vec3 v : sparks[c]) s.add(cyl(6, 12, 5, 16).on(T(v - Vec3{0, 6, 0})));
    B.moving("", "", sp, s, Move::Spark, c);
  }
}
inline void room(Builder& B, Vec3 colour) {
  Poly prof = {{0, kFloorY}, {2500, kFloorY}};
  for (int k = 1; k <= 10; k++) { float a = kPiF / 2 * k / 10; prof.push_back({2500 + 900 * std::sin(a), kFloorY + 900 * (1 - std::cos(a))}); }
  prof.push_back({3400, 3200});
  Material wall{colour, 0, 0.75f, Wall, {}};
  B.add("", "", wall, lathe(prof, 160).flip(), 60).stand = true;
}
}  // namespace kit
