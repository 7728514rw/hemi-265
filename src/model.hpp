// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// The engine itself (see spec.hpp for which one). Millimetres while building, metres once baked.
// +X is the front of the engine, +Y is up, +Z is the driver's side (plugs and
// distributor), -Z the passenger side (Webers and extractors).
#pragma once
#include <string>
#include <vector>
#include "mesh.hpp"
#include "spec.hpp"

enum class Move : int {
  Fixed, Crank, Piston, Rod, Cam, Valve, Spring, Retainer, Rocker, Pushrod, Lifter,
  Chain, Pump, Alternator, Rotor, Throttle, Gas, Spark,
  Balance, Accessory
};
enum Pattern : int { Plain = 0, CastPaint = 1, CastAlloy = 2, Polished = 3, MeshFilter = 4, Rubber = 5, Floor = 6, Wall = 7, GasGlow = 8, Machined = 9, SparkGlow = 10, Liquid = 11 };

struct Material {
  Vec3 color{0.5f, 0.5f, 0.5f};
  float metal = 0, rough = 0.5f;
  int pattern = Plain;
  Vec3 cut{0.62f, 0.62f, 0.63f};      // colour of a sawn face
};
struct Part {
  std::string name, note;
  Material mat;
  Move move = Move::Fixed;
  int idx = 0;                        // cylinder, or valve = cylinder*2 + exhaust
  bool shell = false;                 // sawn by the cutaway
  bool inside = false;                // kept when showing moving parts only
  bool stand = false;                 // doesn't shake with the engine
  bool muffler = false;               // hidden with open pipes
  bool hot = false;                   // extractors glow when worked hard
  MeshData mesh;
  MeshData solid;                     // closed version for sawn faces, if different
  bool hasSolid = false;
  bool noCap = false;                 // inner surface of something already sawn
  uint32_t first = 0, count = 0, base = 0, sFirst = 0, sCount = 0, sBase = 0;
};
struct Model {
  std::vector<Part> parts;
  std::vector<BeltPoint> chain;       // (z, y) millimetres
  float chainLen = 0;
  int links = 0;
};

constexpr float kFloorY = -545;
#if !defined(ENGINE_MGB) && !defined(ENGINE_CLK) && !defined(ENGINE_BA)      // the sixes' own sizes; the others keep theirs with their model
constexpr float kPitch = 112;         // cylinder spacing
constexpr float kDeck = 245, kThrow = 46.735f, kRodL = either(157.f, 146.05f), kPinToCrown = either(40.4f, 51.35f);
constexpr float kLean = 9;            // each valve leans 9 degrees, 18 between them
constexpr float kCamY = 114, kCamZ = 82, kRatio = either(1.46f, 1.707f);   // 245: .420 in at the valve from .246 in at the tappet
constexpr int kChainLinks = 46;
inline float cylX(int c) { return (2.5f - c) * kPitch; }
// Exhaust valves sit E I  I E  E I  I E  E I  I E from the front.
inline float exSide(int c) { return c % 2 == 0 ? 1.f : -1.f; }
#endif

Model buildModel();
Mat4 partTransform(const Part& p, double thetaDeg, float throttle, const Model& m);  // metres
