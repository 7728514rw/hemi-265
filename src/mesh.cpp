// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
#include "mesh.hpp"
#include <unordered_map>

Soup& Soup::add(const Soup& s, const Mat4& m) {
  size_t n = p.size();
  p.reserve(n + s.p.size());
  for (Vec3 v : s.p) p.push_back(mulP(m, v));
  if (dot(cross(m.col(0), m.col(1)), m.col(2)) < 0)
    for (size_t i = n; i < p.size(); i += 3) std::swap(p[i + 1], p[i + 2]);
  return *this;
}
Soup& Soup::flip() {
  for (size_t i = 0; i < p.size(); i += 3) std::swap(p[i + 1], p[i + 2]);
  return *this;
}
Soup& Soup::orient() {
  double v = 0;
  if (p.empty()) return *this;
  Vec3 o = p[0];
  for (size_t i = 0; i < p.size(); i += 3) v += dot(p[i] - o, cross(p[i + 1] - o, p[i + 2] - o));
  if (v < 0) flip();
  return *this;
}

MeshData bake(const Soup& s, float creaseDeg, float scale) {
  MeshData out;
  size_t nt = s.p.size() / 3;
  std::vector<Vec3> fn(nt);
  std::vector<uint32_t> id(s.p.size());
  auto key = [](Vec3 v, float q) {
    auto h = [&](float f) { return (uint64_t)(int64_t)std::llround(f * q) & 0x1fffff; };
    return h(v.x) | h(v.y) << 21 | h(v.z) << 42;
  };
  std::unordered_map<uint64_t, uint32_t> pos;
  pos.reserve(s.p.size());
  for (size_t i = 0; i < s.p.size(); i++) id[i] = pos.try_emplace(key(s.p[i], 200), (uint32_t)pos.size()).first->second;
  std::vector<uint32_t> start(pos.size() + 1, 0), inc;
  for (uint32_t v : id) start[v + 1]++;
  for (size_t i = 1; i < start.size(); i++) start[i] += start[i - 1];
  inc.resize(id.size());
  auto fill = start;
  for (size_t i = 0; i < id.size(); i++) inc[fill[id[i]]++] = (uint32_t)(i / 3);
  for (size_t t = 0; t < nt; t++) fn[t] = cross(s.p[t * 3 + 1] - s.p[t * 3], s.p[t * 3 + 2] - s.p[t * 3]);
  float cc = std::cos(rad(creaseDeg));
  std::unordered_map<uint64_t, std::vector<uint32_t>> weld;
  weld.reserve(s.p.size());
  out.lo = {1e9, 1e9, 1e9}; out.hi = {-1e9, -1e9, -1e9};
  for (size_t t = 0; t < nt; t++) {
    if (len(fn[t]) < 1e-7f) continue;
    Vec3 me = norm(fn[t]);
    for (int k = 0; k < 3; k++) {
      size_t c = t * 3 + k;
      Vec3 n{};
      for (uint32_t j = start[id[c]]; j < start[id[c] + 1]; j++) {
        Vec3 f = fn[inc[j]];
        float l = len(f);
        if (l > 1e-7f && dot(f, me) > cc * l) n = n + f;
      }
      n = norm(n);
      auto& bucket = weld[key(s.p[c], 200) * 31 + key(n, 60)];
      uint32_t found = UINT32_MAX;
      for (uint32_t q : bucket)
        if (len(out.v[q].n - n) < 0.03f && len(out.v[q].p - s.p[c] * scale) < 1e-5f) { found = q; break; }
      if (found == UINT32_MAX) {
        found = (uint32_t)out.v.size();
        Vec3 p = s.p[c] * scale;
        out.v.push_back({p, n});
        bucket.push_back(found);
        out.lo = {std::min(out.lo.x, p.x), std::min(out.lo.y, p.y), std::min(out.lo.z, p.z)};
        out.hi = {std::max(out.hi.x, p.x), std::max(out.hi.y, p.y), std::max(out.hi.z, p.z)};
      }
      out.i.push_back(found);
    }
  }
  return out;
}

// ------------------------------------------------------------------ 2D
Poly circle(float r, int n, Vec2 c, float a0) {
  Poly p;
  for (int i = 0; i < n; i++) {
    float a = a0 + 2 * kPiF * i / n;
    p.push_back({c.x + r * std::cos(a), c.y + r * std::sin(a)});
  }
  return p;
}
Poly roundCorners(const Poly& p, float r, int seg) {
  Poly o;
  int n = (int)p.size();
  for (int i = 0; i < n; i++) {
    Vec2 a = p[(i + n - 1) % n], b = p[i], c = p[(i + 1) % n];
    Vec2 u = norm(a - b), v = norm(c - b);
    float cosA = clampf(dot(u, v), -1, 1), half = std::acos(cosA) / 2;
    if (half > 1.54f) { o.push_back(b); continue; }
    float d = std::min({r / std::tan(half), len(a - b) * 0.48f, len(c - b) * 0.48f});
    float rr = d * std::tan(half);
    Vec2 m = norm(u + v), ctr = b + m * (rr / std::sin(half));
    Vec2 s = b + u * d - ctr, e = b + v * d - ctr;
    float a0 = std::atan2(s.y, s.x), a1 = std::atan2(e.y, e.x), da = a1 - a0;
    while (da > kPiF) da -= 2 * kPiF;
    while (da < -kPiF) da += 2 * kPiF;
    for (int k = 0; k <= seg; k++) {
      float t = a0 + da * k / seg;
      o.push_back({ctr.x + rr * std::cos(t), ctr.y + rr * std::sin(t)});
    }
  }
  return o;
}
static float area(const Poly& p) {
  float a = 0;
  for (size_t i = 0; i < p.size(); i++) a += cross(p[i], p[(i + 1) % p.size()]);
  return a / 2;
}
Poly inset(const Poly& p, float d) {
  Poly o;
  int n = (int)p.size();
  float sg = area(p) > 0 ? 1 : -1;
  for (int i = 0; i < n; i++) {
    Vec2 a = p[(i + n - 1) % n], b = p[i], c = p[(i + 1) % n];
    Vec2 e0 = norm(b - a), e1 = norm(c - b);
    Vec2 n0{-e0.y * sg, e0.x * sg}, n1{-e1.y * sg, e1.x * sg};
    Vec2 m = norm(n0 + n1);
    float k = std::max(0.45f, dot(m, n0));
    o.push_back(b + m * (d / k));
  }
  return o;
}
Poly rrect(float w, float h, float r, int seg, Vec2 c) {
  return roundCorners({{c.x - w / 2, c.y - h / 2}, {c.x + w / 2, c.y - h / 2}, {c.x + w / 2, c.y + h / 2}, {c.x - w / 2, c.y + h / 2}}, r, seg);
}
std::vector<int> triangulate(const Poly& p) {
  std::vector<int> idx, out;
  int n = (int)p.size();
  for (int i = 0; i < n; i++) idx.push_back(i);
  if (area(p) < 0) std::reverse(idx.begin(), idx.end());
  int guard = 0;
  while (idx.size() > 3 && guard < 20000) {
    bool cut = false;
    int m = (int)idx.size();
    for (int i = 0; i < m; i++, guard++) {
      int ia = idx[(i + m - 1) % m], ib = idx[i], ic = idx[(i + 1) % m];
      Vec2 a = p[ia], b = p[ib], c = p[ic];
      float ar = cross(b - a, c - b);
      if (ar <= 1e-6f) { if (ar > -1e-6f) { idx.erase(idx.begin() + i); cut = true; break; } continue; }
      bool ok = true;
      for (int q : idx) {
        if (q == ia || q == ib || q == ic) continue;
        Vec2 v = p[q];
        if (cross(b - a, v - a) > -1e-5f && cross(c - b, v - b) > -1e-5f && cross(a - c, v - c) > -1e-5f &&
            len(v - a) > 1e-4f && len(v - b) > 1e-4f && len(v - c) > 1e-4f) { ok = false; break; }
      }
      if (!ok) continue;
      out.insert(out.end(), {ia, ib, ic});
      idx.erase(idx.begin() + i);
      cut = true;
      break;
    }
    if (!cut) break;
  }
  if (idx.size() == 3) out.insert(out.end(), idx.begin(), idx.end());
  return out;
}

std::vector<BeltPoint> beltPath(const std::vector<Pulley>& P, int arcSeg) {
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
    while (da < 0) da += 2 * kPiF;
    for (int k = 0; k <= arcSeg; k++) {
      float a = a0 + da * k / arcSeg;
      Vec2 m{std::cos(a), std::sin(a)};
      o.push_back({P[i].c + m * P[i].r, m, 0});
    }
  }
  float s = 0;
  for (size_t i = 0; i < o.size(); i++) {
    if (i) s += len(o[i].p - o[i - 1].p);
    o[i].s = s;
  }
  return o;
}

// -------------------------------------------------------------- solids
Soup box(Vec3 c, Vec3 sz, float r, int seg) {
  Soup s;
  Vec3 h = sz * 0.5f;
  r = std::min({r, h.x * 0.99f, h.y * 0.99f, h.z * 0.99f});
  std::vector<float> g;
  auto run = [&](Vec3 n, Vec3 u, Vec3 v) {
    float hu = std::fabs(dot(h, {std::fabs(u.x), std::fabs(u.y), std::fabs(u.z)}));
    float hv = std::fabs(dot(h, {std::fabs(v.x), std::fabs(v.y), std::fabs(v.z)}));
    float hn = std::fabs(dot(h, {std::fabs(n.x), std::fabs(n.y), std::fabs(n.z)}));
    auto pt = [&](int i, int j) {
      auto co = [&](int k, float H) {
        float a = k <= seg ? -1 + (float)k / seg : (float)(k - seg - 1) / seg;
        float base = k <= seg ? -(H - r) : (H - r);
        return std::pair<float, float>{base, std::tan(a * kPiF / 4)};
      };
      auto [bu, au] = co(i, hu);
      auto [bv, av] = co(j, hv);
      Vec3 d = norm(n + u * au + v * av);
      return c + n * (hn - r) + u * bu + v * bv + d * r;
    };
    int m = 2 * seg + 1;
    for (int i = 0; i < m; i++)
      for (int j = 0; j < m; j++) s.quad(pt(i, j), pt(i + 1, j), pt(i + 1, j + 1), pt(i, j + 1));
  };
  run({1, 0, 0}, {0, 1, 0}, {0, 0, 1}); run({-1, 0, 0}, {0, 0, 1}, {0, 1, 0});
  run({0, 1, 0}, {0, 0, 1}, {1, 0, 0}); run({0, -1, 0}, {1, 0, 0}, {0, 0, 1});
  run({0, 0, 1}, {1, 0, 0}, {0, 1, 0}); run({0, 0, -1}, {0, 1, 0}, {1, 0, 0});
  return s;
}

Soup lathe(const Poly& p, int seg) {
  Soup s;
  for (size_t k = 0; k + 1 < p.size(); k++)
    for (int i = 0; i < seg; i++) {
      float a = 2 * kPiF * i / seg, b = 2 * kPiF * ((i + 1) % seg) / seg;
      auto P = [&](Vec2 q, float t) { return Vec3{q.x * std::cos(t), q.y, -q.x * std::sin(t)}; };
      Vec3 A = P(p[k], a), B = P(p[k], b), C = P(p[k + 1], b), D = P(p[k + 1], a);
      if (p[k].x > 1e-5f) s.tri(A, B, C);
      if (p[k + 1].x > 1e-5f) s.tri(A, C, D);
    }
  return s;
}
Soup cyl(float r, float h, float b, int seg) {
  b = std::min({b, r * 0.9f, h * 0.45f});
  return lathe({{0, 0}, {r - b, 0}, {r - b * 0.3f, b * 0.3f}, {r, b}, {r, h - b}, {r - b * 0.3f, h - b * 0.3f}, {r - b, h}, {0, h}}, seg);
}
Soup ringCyl(float ro, float ri, float h, float b, int seg) {
  return lathe({{ri, 0}, {ro - b, 0}, {ro, b}, {ro, h - b}, {ro - b, h}, {ri, h}, {ri, 0}}, seg);
}

Soup extrude(const Poly& p, float h, float bevel, int bs) {
  Soup s;
  std::vector<std::pair<Poly, float>> lv;
  if (bevel > 0) {
    for (int k = 0; k <= bs; k++) {
      float a = kPiF / 2 * k / bs;
      lv.push_back({inset(p, bevel * (1 - std::sin(a))), bevel * (1 - std::cos(a))});
    }
    for (int k = bs; k >= 0; k--) {
      float a = kPiF / 2 * k / bs;
      lv.push_back({inset(p, bevel * (1 - std::sin(a))), h - bevel * (1 - std::cos(a))});
    }
  } else {
    lv = {{p, 0}, {p, h}};
  }
  int n = (int)p.size();
  for (size_t k = 0; k + 1 < lv.size(); k++)
    for (int i = 0; i < n; i++) {
      int j = (i + 1) % n;
      Vec2 a = lv[k].first[i], b = lv[k].first[j], c = lv[k + 1].first[j], d = lv[k + 1].first[i];
      s.quad({a.x, a.y, lv[k].second}, {b.x, b.y, lv[k].second}, {c.x, c.y, lv[k + 1].second}, {d.x, d.y, lv[k + 1].second});
    }
  bool ccw = area(p) > 0;
  auto cap = [&](const Poly& q, float z, bool up) {
    auto t = triangulate(q);
    for (size_t i = 0; i + 2 < t.size(); i += 3) {
      Vec3 a{q[t[i]].x, q[t[i]].y, z}, b{q[t[i + 1]].x, q[t[i + 1]].y, z}, c{q[t[i + 2]].x, q[t[i + 2]].y, z};
      if (up == ccw) s.tri(a, b, c); else s.tri(a, c, b);
    }
  };
  cap(lv.front().first, 0, false);
  cap(lv.back().first, h, true);
  return s.orient(), s;
}
Soup extrudeX(const Poly& zy, float x0, float x1, float bevel) {
  Soup e = extrude(zy, std::fabs(x1 - x0), bevel), r;
  for (Vec3 v : e.p) r.p.push_back({std::min(x0, x1) + v.z, v.y, v.x});
  r.orient();
  return r;
}

Soup loft(const std::vector<Path>& R, bool cap0, bool cap1, bool loop) {
  Soup s;
  int m = (int)R.size(), n = (int)R[0].size();
  for (int k = 0; k < (loop ? m : m - 1); k++)
    for (int i = 0; i < n; i++) {
      int j = (i + 1) % n, l = (k + 1) % m;
      s.quad(R[k][i], R[k][j], R[l][j], R[l][i]);
    }
  auto cap = [&](const Path& r, bool rev) {
    Vec3 c{};
    for (Vec3 v : r) c = c + v;
    c = c * (1.f / n);
    for (int i = 0; i < n; i++) rev ? s.tri(c, r[(i + 1) % n], r[i]) : s.tri(c, r[i], r[(i + 1) % n]);
  };
  if (cap0) cap(R.front(), true);
  if (cap1) cap(R.back(), false);
  if ((cap0 && cap1) || loop) s.orient();
  return s;
}

Path smooth(const Path& c, int per) {
  Path o;
  int n = (int)c.size();
  for (int i = 0; i + 1 < n; i++) {
    Vec3 p0 = c[std::max(0, i - 1)], p1 = c[i], p2 = c[i + 1], p3 = c[std::min(n - 1, i + 2)];
    auto knot = [](Vec3 a, Vec3 b) { return std::max(0.01f, std::sqrt(len(b - a))); };
    float t0 = 0, t1 = t0 + knot(p0, p1), t2 = t1 + knot(p1, p2), t3 = t2 + knot(p2, p3);
    for (int k = 0; k < per; k++) {
      float t = t1 + (t2 - t1) * k / per;
      auto mix = [&](Vec3 a, Vec3 b, float ta, float tb) { return a * ((tb - t) / (tb - ta)) + b * ((t - ta) / (tb - ta)); };
      Vec3 A1 = mix(p0, p1, t0, t1), A2 = mix(p1, p2, t1, t2), A3 = mix(p2, p3, t2, t3);
      o.push_back(mix(mix(A1, A2, t0, t2), mix(A2, A3, t1, t3), t1, t2));
    }
  }
  o.push_back(c.back());
  return o;
}

Soup tubeR(const Path& P, const std::function<float(float)>& rf, int seg, bool caps) {
  std::vector<Path> rings;
  int n = (int)P.size();
  Vec3 u{};
  for (int i = 0; i < n; i++) {
    Vec3 t = norm(P[std::min(i + 1, n - 1)] - P[std::max(i - 1, 0)]);
    if (i == 0) u = norm(cross(t, std::fabs(t.y) < 0.9f ? Vec3{0, 1, 0} : Vec3{1, 0, 0}));
    u = norm(u - t * dot(u, t));
    Vec3 v = cross(t, u);
    float r = rf((float)i / (n - 1));
    Path ring;
    for (int k = 0; k < seg; k++) {
      float a = 2 * kPiF * k / seg;
      ring.push_back(P[i] + u * (r * std::cos(a)) + v * (r * std::sin(a)));
    }
    rings.push_back(ring);
  }
  Soup s = loft(rings, caps, caps);
  return s;
}
Soup tube(const Path& p, float r, int seg, bool caps) { return tubeR(p, [r](float) { return r; }, seg, caps); }

Soup bolt(float sz, float h, bool washer) {
  Soup s;
  float r = sz * 0.577f;
  if (h <= 0) h = sz * 0.62f;
  float y = 0;
  if (washer) { s.add(cyl(sz * 0.78f, sz * 0.12f, 0.3f, 20)); y = sz * 0.1f; }
  s.add(lathe({{0, 0}, {r, 0}, {r, h * 0.82f}, {r * 0.80f, h}, {0, h}}, 6), T(0, y, 0));
  return s;
}
Soup spring(float r, float w, float h, float turns, int seg) {
  Path p;
  int n = (int)(turns * 22);
  for (int i = 0; i <= n; i++) {
    float t = (float)i / n, a = t * turns * 2 * kPiF;
    p.push_back({r * std::cos(a), w + (h - 2 * w) * t, r * std::sin(a)});
  }
  return tube(p, w, seg > 10 ? 9 : seg);
}
Soup gear(int teeth, float r0, float r1, float w, float hole) {
  Poly p;
  for (int i = 0; i < teeth; i++) {
    float a = 2 * kPiF * i / teeth, s = 2 * kPiF / teeth;
    for (auto [f, r] : {std::pair{-0.36f, r0}, {-0.16f, r1}, {0.16f, r1}, {0.36f, r0}}) p.push_back({r * std::cos(a + f * s), r * std::sin(a + f * s)});
  }
  (void)hole;
  return extrude(p, w).on(T(0, 0, -w / 2));
}

Soup holedPlate(float x0, float x1, float z0, float z1, float y, const std::vector<float>& cx, float r, int seg) {
  Soup s;
  std::vector<float> c = cx;
  std::sort(c.begin(), c.end());
  for (size_t k = 0; k < c.size(); k++) {
    float a = k ? (c[k - 1] + c[k]) / 2 : x0, b = k + 1 < c.size() ? (c[k] + c[k + 1]) / 2 : x1;
    auto rim = [&](float t) {              // point where the ray at angle t meets the cell's edge
      float dx = std::cos(t), dz = std::sin(t);
      float tx = dx > 1e-6f ? (b - c[k]) / dx : dx < -1e-6f ? (a - c[k]) / dx : 1e9f;
      float tz = dz > 1e-6f ? z1 / dz : dz < -1e-6f ? z0 / dz : 1e9f;
      float q = std::min(tx, tz);
      return Vec3{c[k] + dx * q, y, dz * q};
    };
    std::vector<float> ang;
    for (int i = 0; i < seg; i++) ang.push_back(-kPiF + 2 * kPiF * i / seg);
    for (Vec2 q : {Vec2{b - c[k], z1}, Vec2{a - c[k], z1}, Vec2{b - c[k], z0}, Vec2{a - c[k], z0}}) ang.push_back(std::atan2(q.y, q.x));
    std::sort(ang.begin(), ang.end());
    for (size_t i = 0; i < ang.size(); i++) {
      float t0 = ang[i], t1 = i + 1 < ang.size() ? ang[i + 1] : ang[0] + 2 * kPiF;
      if (t1 - t0 < 1e-5f) continue;
      Vec3 p0{c[k] + r * std::cos(t0), y, r * std::sin(t0)}, p1{c[k] + r * std::cos(t1), y, r * std::sin(t1)};
      s.quad(p0, p1, rim(t1), rim(t0));
    }
  }
  return s;                                // wound to face +Y
}
