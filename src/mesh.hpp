// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Small solid-modelling kit. Everything is built in millimetres as loose
// triangles, then welded and smoothed in bake().
#pragma once
#include <cstdint>
#include <functional>
#include <vector>
#include "math.hpp"

using Poly = std::vector<Vec2>;
using Path = std::vector<Vec3>;

struct Soup {
  std::vector<Vec3> p;
  void tri(Vec3 a, Vec3 b, Vec3 c) { p.push_back(a); p.push_back(b); p.push_back(c); }
  void quad(Vec3 a, Vec3 b, Vec3 c, Vec3 d) { tri(a, b, c); tri(a, c, d); }
  Soup& add(const Soup& s) { p.insert(p.end(), s.p.begin(), s.p.end()); return *this; }
  Soup& add(const Soup& s, const Mat4& m);
  Soup& flip();
  Soup& orient();                       // makes a closed solid face outwards
  Soup on(const Mat4& m) const { Soup r; r.add(*this, m); return r; }
};

struct Vertex { Vec3 p, n; };
struct MeshData {
  std::vector<Vertex> v;
  std::vector<uint32_t> i;
  Vec3 lo, hi;
};
MeshData bake(const Soup& s, float creaseDeg = 38, float scale = 0.001f);

// 2D helpers
Poly circle(float r, int n, Vec2 c = {}, float a0 = 0);
Poly roundCorners(const Poly& p, float r, int seg = 4);
Poly inset(const Poly& p, float d);
Poly rrect(float w, float h, float r, int seg = 5, Vec2 c = {});
std::vector<int> triangulate(const Poly& p);
struct Pulley { Vec2 c; float r; };
struct BeltPoint { Vec2 p, n; float s; };
std::vector<BeltPoint> beltPath(const std::vector<Pulley>& p, int arcSeg);   // counter-clockwise order

// solids
Soup box(Vec3 c, Vec3 size, float r = 1.5f, int seg = 2);
Soup lathe(const Poly& radiusHeight, int seg = 40);                          // around +Y
Soup cyl(float r, float h, float bevel = 1, int seg = 32);                   // from y=0 up
Soup ringCyl(float rOut, float rIn, float h, float bevel = 0.8f, int seg = 40);
Soup extrude(const Poly& p, float h, float bevel = 0, int bevelSeg = 2);     // along +Z from 0
Soup extrudeX(const Poly& zy, float x0, float x1, float bevel = 0);          // (z,y) outline along X
Soup loft(const std::vector<Path>& rings, bool cap0, bool cap1, bool loop = false);
Soup tube(const Path& path, float r, int seg = 14, bool caps = true);
Soup tubeR(const Path& path, const std::function<float(float)>& r, int seg = 18, bool caps = true);
Soup bolt(float size, float headH = 0, bool washer = true);                  // sits on y=0, head up
Soup spring(float r, float wire, float h, float turns, int seg = 14);
Soup gear(int teeth, float rRoot, float rTip, float w, float hole = 0);      // along +Z, centred
// Flat plate in XZ at height y with a row of round holes, facing up.
Soup holedPlate(float x0, float x1, float z0, float z1, float y, const std::vector<float>& cx, float r, int seg = 48);
Path smooth(const Path& ctrl, int perSpan = 10);
