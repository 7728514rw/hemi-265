// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// 2003 Ford BA Falcon E-Gas: the 4.0 litre Barra straight six, running on LPG. Exhaust on the right (+Z), intake on the left (-Z).
// Bore, stroke, rod length, journals, valve sizes, lift and cam timing come from Ford's Falcon workshop manual, and the
// layout from its drawings. Cylinder spacing, valve angle, the castings' exact shapes and the gas gear's shape are estimated.
#ifdef ENGINE_BA
#include "kit.hpp"
using namespace kit;

namespace {
const float R = 46.125f, kThrow = 49.655f, kRodL = 153.85f, kCrown = 32, kDeck = 236.1f, kPitch = 103.6f, X0 = -322, X1 = 322, kRoof = 100;
const float kB = 13.5f * D2R, kPeak = 13.5f, kVz = 19, kTip = 104, kArm = 37, kBase = 16, kRollV = 18.1f, kFloorIn = 286, kHeadTop = 326;
const float kChainX = 346, kCrankSp = 30.6f, kBeltX = 404, kPortY = 274, kRatio = 2.04f;
struct Wheel { float z, y, r; };
const Wheel crankP{0, 0, 78}, altP{185, 8, 29}, idleA{190, 235, 38}, waterP{132, 128, -52}, idleB{30, 228, 36}, tensP{-70, 150, -36}, acP{-185, 62, 58};

float cylX(int c) { return (2.5f - c) * kPitch; }
float mainX(int k) { return (3 - k) * kPitch; }
float sgn(bool ex) { return ex ? 1.f : -1.f; }
Vec3 axisOf(bool ex) { return {0, std::cos(kB), sgn(ex) * std::sin(kB)}; }
Vec3 outOf(bool ex) { return {0, -std::sin(kB), sgn(ex) * std::cos(kB)}; }
float valveX(int c, int k) { return cylX(c) + (k & 1 ? -1.f : 1.f) * (k < 2 ? 19.f : 17.5f); }      // 0 and 1 are the intakes, 2 and 3 the exhausts
float valveR(bool ex) { return ex ? 16.f : 17.5f; }
float roofY(float z) { return kDeck + kPeak - std::fabs(z) * std::tan(kB); }
Vec3 seat(int c, int k) { return {valveX(c, k), roofY(kVz), sgn(k > 1) * kVz}; }
// Drawing space for one valve: x along the engine, y up the valve's own axis, z away from the middle of the head.
Mat4 along(bool ex, Vec3 o) { return basis({1, 0, 0}, axisOf(ex), outOf(ex), o); }
Vec3 camAt(bool ex) { Vec3 q = Vec3{0, roofY(kVz), sgn(ex) * kVz} + axisOf(ex) * (kTip + 13.5f + kBase) + outOf(ex) * kRollV; return q; }
std::vector<float> bores() { std::vector<float> b; for (int c = 0; c < 6; c++) b.push_back(cylX(c)); return b; }

Material iron{{0.075f, 0.076f, 0.080f}, 0, 0.42f, CastPaint, {0.58f, 0.58f, 0.59f}};
Material castAlloy{{0.62f, 0.62f, 0.63f}, 1, 0.48f, CastAlloy, {0.66f, 0.66f, 0.67f}};
Material headAlloy{{0.70f, 0.70f, 0.71f}, 1, 0.44f, CastAlloy, {0.74f, 0.74f, 0.745f}};
Material satinAlloy{{0.50f, 0.50f, 0.51f}, 1, 0.52f, CastAlloy, {0.70f, 0.70f, 0.71f}};
Material coverM{{0.34f, 0.345f, 0.36f}, 1, 0.42f, CastAlloy, {0.62f, 0.62f, 0.63f}};
Material plastic{{0.017f, 0.017f, 0.018f}, 0, 0.42f, Plain, {0.05f, 0.05f, 0.05f}};
Material guideM{{0.10f, 0.075f, 0.045f}, 0, 0.40f, Plain, {0.12f, 0.09f, 0.06f}};
Material pistonC{{0.56f, 0.56f, 0.58f}, 1, 0.44f, Machined, {0.72f, 0.72f, 0.73f}};

void block(Builder& B) {
  const Poly o = {{-120, -10}, {-96, -10}, {-92, 40}, {-60, kRoof}, {60, kRoof}, {92, 40}, {96, -10}, {120, -10}, {120, 2}, {107, 8}, {105, 50}, {76, 106}, {68, 122}, {68, 216},
                  {86, 224}, {86, kDeck}, {-86, kDeck}, {-86, 224}, {-68, 216}, {-68, 122}, {-76, 106}, {-105, 50}, {-107, 8}, {-120, 2}};
  Soup s, in, bore, all = skin(o, X0, X1, {kDeck, kRoof});
  for (size_t i = 0; i < all.p.size(); i += 3) {
    Vec3 a = all.p[i], b = all.p[i + 1], c = all.p[i + 2];
    bool end = std::fabs(a.x - b.x) < 0.1f && std::fabs(b.x - c.x) < 0.1f;
    auto inC = [](Vec3 v) { return std::fabs(v.z) < 96.2f && v.y < kRoof + 0.1f; };
    (!end && inC(a) && inC(b) && inC(c) ? in : s).tri(a, b, c);
  }
  s.add(holedPlate(X0, X1, -86, 86, kDeck, bores(), R, 56));
  in.add(holedPlate(X0, X1, -60, 60, kRoof, bores(), R, 56).flip());
  for (float x : bores()) bore.add(lathe({{R, kRoof}, {R, kDeck}}, 56).flip(), T(x, 0, 0));
  Poly web = {{-95, -10}, {-91, 40}, {-60, kRoof + 1}, {60, kRoof + 1}, {91, 40}, {95, -10}, {34.5f, -10}, {34.5f, -1}};
  for (int k = 1; k < 12; k++) web.push_back({34.5f * std::cos(k * kPiF / 12), -1 + 34.5f * std::sin(k * kPiF / 12)});
  web.push_back({-34.5f, -1}); web.push_back({-34.5f, -10});
  for (int k = 0; k < 7; k++) in.add(extrudeX(web, mainX(k) - 11, mainX(k) + 11));
  // ribs and bosses
  for (int k = 0; k < 7; k++) for (float z : {-1.f, 1.f}) {
    const float x = mainX(k) * 0.985f;
    s.add(box({x, 168, z * 67}, {12, 104, 9}, 4)); s.add(box({x, 26, z * 106}, {13, 46, 10}, 4));
    s.add(box({0, 0, 0}, {12, 62, 9}, 4).on(T(x, 78, z * 91) * RX(-z * 27.4f * D2R)));
  }
  for (float z : {-1.f, 1.f}) { s.add(box({0, 150, z * 67}, {620, 9, 9}, 3)); s.add(box({0, 52, z * 104}, {626, 10, 10}, 3)); for (float x : bores()) s.add(box({x, 186, z * 63}, {64, 58, 15}, 7, 4)); }
  s.add(cyl(46, 22, 5, 44).on(aim({196, 62, -98}, {0, -0.42f, -0.91f})));                       // oil filter pad
  for (float z : {-1.f, 1.f}) s.add(box({60, 42, z * 112}, {96, 62, 22}, 6));                   // engine mount pads
  Part& p = B.add("Engine block", "Cast iron, 92.25 mm bore and 99.31 mm stroke, which makes 3,984 cc. Heavy but famously tough.", iron, s);
  p.shell = p.hasSolid = true;
  { Soup whole = s; whole.add(in); whole.add(bore); p.solid = bake(whole); }
  Part& pi = B.add("Crankcase", "", bareIron, in); pi.shell = pi.noCap = true;
  Part& pb = B.add("Cylinder bore", "92.25 mm across. The stroke is longer than the bore is wide, and that is where the strong low-down pull comes from.", honed, bore); pb.shell = pb.noCap = true;

  Soup plugs, caps, bolts, knock;
  for (float z : {-1.f, 1.f}) for (int c = 0; c < 6; c += 1) plugs.add(lathe({{0, 1}, {15, 1}, {17, 5}, {20, 5}, {21, -4}}, 28), aim({cylX(c), 184, z * 71}, {0, 0, z}));
  B.add("Core plugs", "Pressed plugs that seal the holes left from casting the water jacket. A weeping one is a common leak on an older engine.", zinc, plugs).shell = true;
  Poly cp;
  for (int k = 0; k <= 12; k++) cp.push_back({34.5f * std::cos(kPiF + k * kPiF / 12), -1 + 34.5f * std::sin(kPiF + k * kPiF / 12)});
  for (Vec2 v : {Vec2{92, -1}, Vec2{92, -30}, Vec2{62, -36}, Vec2{40, -58}, Vec2{-40, -58}, Vec2{-62, -36}, Vec2{-92, -30}, Vec2{-92, -1}}) cp.push_back(v);
  for (int k = 0; k < 7; k++) { caps.add(extrudeX(cp, mainX(k) - 10, mainX(k) + 10, 1.2f)); for (float z : {-50.f, 50.f}) bolts.add(bolt(15, 10), aim({mainX(k), -46, z}, {0, -1, 0})); }
  B.add("Main bearing caps", "Seven of them, one either side of every cylinder. Extra bolts come in sideways through the sump to brace them.", forged, caps).inside = true;
  B.add("Main cap bolts", "", steel, bolts).inside = true;
  for (float x : {92.f, -92.f}) { knock.add(cyl(13, 20, 3, 28).on(aim({x, 168, -76}, {0, 0, -1}))); knock.add(bolt(13, 8).on(aim({x, 168, -96}, {0, 0, -1}))); }
  B.add("Knock sensors", "Microphones bolted to the block. If they hear the engine pinging, the computer pulls the timing back.", plastic, knock);
}

Path portPath(int c, int k) {
  const float s = sgn(k > 1), x = valveX(c, k), m = cylX(c) + (x - cylX(c)) * 0.45f;
  Vec3 q = seat(c, k), a = axisOf(k > 1);
  return smooth({q, q + a * 14, {lerp(x, m, 0.45f), 265, s * 44}, {m, 269, s * 70}, {m, kPortY - 1, s * 97.5f}}, 8);
}

void head(Builder& B) {
  const Poly o = {{-88, kDeck}, {88, kDeck}, {88, 250}, {96, 257}, {96, 304}, {108, 312}, {108, kHeadTop}, {98, kHeadTop}, {98, 313}, {87, 305}, {87, kFloorIn}, {-87, kFloorIn},
                  {-87, 305}, {-98, 313}, {-98, kHeadTop}, {-108, kHeadTop}, {-108, 312}, {-96, 304}, {-96, 257}, {-88, 250}};
  Soup s = skin(o, X0, X1, {kDeck}), solid = extrudeX(o, X0, X1), in, seats, guides, tubes;
  s.add(holedPlate(X0, X1, -88, 88, kDeck, bores(), R, 72).flip());
  for (int c = 0; c < 6; c++) {
    std::vector<Path> rg;
    auto ring = [&](float r, bool roof) { Path p; for (int i = 0; i < 72; i++) { float a = 2 * kPiF * i / 72, z = r * std::sin(a); p.push_back({cylX(c) + r * std::cos(a), roof ? roofY(z) : kDeck, z}); } return p; };
    rg.push_back(ring(0.01f, false)); rg.push_back(ring(R, false));
    for (int k = 0; k <= 24; k++) rg.push_back(ring(std::max(0.01f, R * (1 - k / 24.f)), true));
    Soup room = loft(rg, true, true).flip();                               // a pent roof, like a tent over the piston
    solid.add(room);
    in.add(without(room, [&](Vec3 a, Vec3 b, Vec3 d) {
      if (a.y < kDeck + 0.02f && b.y < kDeck + 0.02f && d.y < kDeck + 0.02f) return true;
      Vec3 m = (a + b + d) * (1 / 3.f);
      if (std::hypot(m.x - cylX(c), m.z) < 6.5f) return true;
      for (int k = 0; k < 4; k++) { Vec3 e = m - seat(c, k), ax = axisOf(k > 1); if (len(e - ax * dot(e, ax)) < valveR(k > 1) - 2.2f) return true; }
      return false; }));
    for (int k = 0; k < 4; k++) {
      const bool ex = k > 1; const float r = ex ? 13.6f : 15.2f; Path pp = portPath(c, k);
      in.add(tube(pp, r, 28, false).flip()); solid.add(tube(pp, r, 28, true).orient().flip());
      seats.add(ringCyl(valveR(ex) + 1.6f, valveR(ex) - 3.2f, 5, 1, 40).on(aim(seat(c, k) - axisOf(ex) * 0.5f, axisOf(ex))));
      guides.add(ringCyl(5, 3.1f, 36, 1, 20).on(aim(seat(c, k) + axisOf(ex) * 16, axisOf(ex))));
    }
    tubes.add(ringCyl(19, 14.5f, 118, 1.5f, 36).on(T(cylX(c), kFloorIn - 2, 0)));
  }
  Soup deco;
  for (float x : {X0 + 6, X1 - 6}) deco.add(box({x, 305, 0}, {12, 40, 196}, 2));
  for (int c = 0; c < 6; c++) {
    deco.add(box({cylX(c), kPortY, 95}, {74, 52, 11}, 6)); deco.add(box({cylX(c), kPortY, -95}, {78, 54, 11}, 6));
  }
  for (int k = 0; k < 7; k++) for (float z : {-1.f, 1.f}) deco.add(box({mainX(k) * 0.985f, 278, z * 95}, {13, 52, 11}, 4));
  for (int k = 0; k < 7; k++) for (bool ex : {false, true}) {               // posts the camshafts sit on
    const Vec3 C = camAt(ex); const float x = k == 0 ? 304.f : k == 6 ? -306.f : mainX(k);
    deco.add(box({x, (kFloorIn + C.y) / 2 - 2, C.z}, {15, C.y + 2 - kFloorIn, 46}, 2));
  }
  s.add(deco); solid.add(deco); s.add(tubes); solid.add(tubes);
  Part& p = B.add("Cylinder head", "Alloy, with two camshafts and four valves for each cylinder. Fuel and air come in on the left, exhaust goes out on the right.", headAlloy, s); p.shell = p.hasSolid = true; p.solid = bake(solid);
  Part& q = B.add("Combustion chamber", "Shaped like a tent, with the spark plug right at the top. The gas version squeezes harder than the petrol one: 10.7 to 1 instead of 9.7, because LPG resists knock.", headAlloy, in, 24); q.shell = q.noCap = true;
  B.add("Valve seats", "Hardened on the gas engine. LPG burns dry, so soft seats would wear away quickly.", steel, seats).inside = true;
  B.add("Valve guides", "", brass, guides).inside = true;

  Soup bolts, coil, tops, boots, metal, white;
  Material cer{{0.82f, 0.81f, 0.78f}, 0, 0.12f, Plain, {0.9f, 0.9f, 0.9f}};
  for (int c = 0; c < 6; c++) {
    const float x = cylX(c);
    metal.add(cyl(6, 26, 0.5f, 18).on(T(x, roofY(0) - 3, 0))); metal.add(bolt(16, 12, true).on(T(x, roofY(0) + 22, 0)));
    white.add(lathe({{0, 0}, {5.5f, 0}, {5.5f, 6}, {4.6f, 10}, {4.4f, 30}, {0, 30}}, 20).on(T(x, roofY(0) + 33, 0)));
    boots.add(lathe({{0, 0}, {9.5f, 0}, {10.5f, 5}, {10.5f, 70}, {12.5f, 80}, {12.5f, 104}, {0, 104}}, 28).on(T(x, 304, 0)));
    coil.add(box({x, 416, -4}, {34, 20, 56}, 5, 3)); coil.add(box({x, 418, -38}, {22, 15, 20}, 3)); tops.add(bolt(10, 6).on(T(x, 425, 16)));
  }
  const char* pn = "Ford lists a special plug for the gas engine, with a smaller 1.1 mm gap. LPG is harder to light than petrol, so worn plugs show up as a misfire.";
  auto keep = [](Part& w) { w.shell = false; };
  keep(B.add("Spark plugs", pn, zinc, metal)); keep(B.add("Spark plugs", pn, cer, white)); keep(B.add("Coil boots", "", rubber, boots));
  B.add("Ignition coil", "One sits on top of every spark plug, so there are no plug leads and no distributor.", plastic, coil); B.add("Ignition coil bolts", "", zinc, tops);
}

void covers(Builder& B) {
  const Poly out = roundCorners({{-110, 326}, {-110, 333}, {-102, 336}, {-99, 376}, {-84, 402}, {-58, 406}, {58, 406}, {84, 402}, {99, 376}, {102, 336}, {110, 333}, {110, 326}}, 7, 4);
  const float x0 = -324, x1 = 384;
  auto ring = [&](float x, float gap) {
    const float f = smoothstepf(300, 322, x), e = 13 * std::max(smoothstepf(-304, -324, x), smoothstepf(364, 384, x));
    Path r;
    for (Vec2 v : out) {                                                    // taller and wider at the front, where it clears the cam sprockets
      float up = clampf((v.y - 336) / 26, 0, 1), top = clampf((v.y - 376) / 24, 0, 1), sd = v.x > 0 ? 1.f : -1.f, w = clampf(std::fabs(v.x) / 58, 0, 1);
      r.push_back({x, v.y + 44 * f * top - (e * 0.9f + gap) * top, v.x + sd * w * 33 * f - sd * w * (e * 0.7f * up + gap)});
    }
    return r;
  };
  std::vector<Path> o, i;
  for (int k = 0; k <= 177; k++) { float x = x0 + k * 4.f; o.push_back(ring(x, 0)); i.push_back(ring(clampf(x, x0 + 3, x1 - 3), 3)); }
  Soup s = loft(o, true, true), n = loft(i, true, true).orient().flip(), rib;
  for (int k = 0; k < 5; k++) for (float z : {-76.f, 76.f}) rib.add(box({(k - 2) * kPitch, 404.5f, z}, {7, 5, 34}, 2));
  s.add(rib); Soup solid = s; solid.add(n);
  Part& p = B.add("Cam cover", "Ford's manual gives 10 Nm for the short bolts. Oil sitting in the spark plug holes means the seals under this cover have gone hard.", coverM, s, 50); p.shell = p.hasSolid = true; p.solid = bake(solid);
  Soup cb;
  for (int k = 0; k < 4; k++) for (float z : {-104.f, 104.f}) cb.add(bolt(10, 8).on(T(270 - k * 184.f, 333, z)));
  for (float z : {-126.f, 126.f}) cb.add(bolt(12, 10).on(T(352, 334, z)));
  B.add("Cam cover bolts", "", zinc, cb).shell = true;
  // plastic lid over the coils
  Poly lid = roundCorners({{-316, -52}, {286, -52}, {296, -40}, {296, 40}, {286, 52}, {-316, 52}}, 16, 5);
  Soup l = extrude(lid, 26, 8, 4).on(T(0, 407, 0) * RX(-kPiF / 2)).orient(), li = extrude(inset(lid, 3), 25, 6, 3).on(T(0, 404.5f, 0) * RX(-kPiF / 2)).orient().flip(), ls = l; ls.add(li);
  l = without(l, [](Vec3 a, Vec3 b, Vec3 c) { return a.y < 407.1f && b.y < 407.1f && c.y < 407.1f; });
  Part& q = B.add("Coil cover", "Lifts off to reach the coils and plugs.", plastic, l); q.shell = q.hasSolid = true; q.solid = bake(ls);
  B.add("Coil cover", "", alloyFine, flatText("E-GAS", 58, {-60, 433.6f, 0}, {-1, 0, 0}, {0, 0, 1}), 60).shell = true;
  Soup cap = lathe({{0, 0}, {21, 0}, {21, 10}, {30, 12}, {31, 15}, {31, 25}, {27, 29}, {0, 30}}, 40);
  for (int k = 0; k < 10; k++) cap.add(box({30, 19, 0}, {5, 11, 8}, 2).on(RY(k * 36 * D2R)));
  B.add("Oil filler cap", "", plastic, cap.on(T(196, 428, 0))).shell = true;

  // timing cover
  const Poly half = {{0, -62}, {70, -62}, {86, -22}, {88, 40}, {84, 110}, {101, 190}, {120, 250}, {143, 300}, {143, 326}, {0, 326}};
  Poly tc = half; for (int k = (int)half.size() - 2; k > 0; k--) tc.push_back({-half[k].x, half[k].y});
  tc = roundCorners(tc, 12, 5);
  Soup t = extrude(tc, 52, 7, 3).on(facing(376)).orient(), ti = extrude(inset(tc, 4), 47, 5, 2).on(facing(372)).orient().flip(), whole;
  t.add(extrude(circle(52, 40), 9, 3).on(facing(382)).orient());
  for (float z : {-1.f, 1.f}) { t.add(box({0, 0, 0}, {10, 226, 9}, 3).on(T(376, 186, z * 72) * RX(z * 0.16f))); t.add(box({0, 0, 0}, {10, 236, 9}, 3).on(T(376, 190, z * 26) * RX(z * 0.06f))); }
  t.add(box({362, 246, 160}, {22, 20, 70}, 6)); t.add(box({362, 208, 150}, {22, 18, 96}, 6));     // arms that carry the outer idler
  whole = t; whole.add(ti);
  Part& tp = B.add("Timing cover", "Alloy. The oil pump sits behind it on the nose of the crank, and the timing chain runs up to both camshafts.", castAlloy, t); tp.shell = tp.hasSolid = true; tp.solid = bake(whole);
  Soup tb; for (Vec2 v : {Vec2{128, 312}, Vec2{118, 262}, Vec2{96, 192}, Vec2{82, 118}, Vec2{84, 30}}) for (float z : {-1.f, 1.f}) tb.add(bolt(12, 8).on(aim({375, v.y, z * v.x}, {1, 0, 0})));
  B.add("Timing cover bolts", "", zinc, tb).shell = true;
}

void bottomEnd(Builder& B) {
  Soup webs, js;
  const Poly w = crankWeb(kThrow, 33, 72);
  for (int c = 0; c < 6; c++) {
    Mat4 at = RX((float)sim::kFireAt[c] * D2R);
    webs.add(extrude(w, 18, 2.2f).on(at * facing(cylX(c) + 33.5f))); webs.add(extrude(w, 18, 2.2f).on(at * facing(cylX(c) - 15.5f)));
    js.add(cyl(26.97f, 32, 0.5f, 40).on(at * aim({cylX(c) - 16, kThrow, 0}, {1, 0, 0})));
  }
  js.add(axle(33.7f, -330, 322, 1, 44)); js.add(axle(19, 320, 424, 1, 32));
  B.moving("Crankshaft", "The throws sit 120 degrees apart, in pairs. A straight six cancels out its own shaking, so it runs smoothly without any balance shafts.", forged, webs, Move::Crank);
  B.moving("Crankshaft journals", "Main journals 67.5 mm across, crankpins 53.9 mm.", journal, js, Move::Crank);
  PistonSet p = makePiston(R, kCrown, 28, 11.58f, 2);
  Soup rod = makeRod(kRodL, 11.58f, 26.97f, 27);
  for (int c = 0; c < 6; c++) {
    B.moving("Piston", "The gas engine has its own pistons. They raise the compression to 10.7 to 1, which wins back some of the power LPG gives away.", pistonC, p.body, Move::Piston, c, 30);
    B.moving("Piston rings", "", journal, p.rings, Move::Piston, c); B.moving("Gudgeon pin", "", journal, p.pin, Move::Piston, c);
    B.moving("Connecting rod", "153.85 mm between centres.", forged, rod, Move::Rod, c);
  }
  Soup fp = lathe({{0, 0}, {44, 0}, {46, 4}, {62, 6}, {130, 6}, {138, 2}, {148, 2}, {148, 7}, {136, 10}, {0, 10}}, 96).on(aim({-331, 0, 0}, {-1, 0, 0}));
  for (int k = 0; k < 6; k++) fp.add(bolt(15).on(RX(k * 60 * D2R) * aim({-341, 28, 0}, {-1, 0, 0})));
  for (int k = 0; k < 4; k++) fp.add(bolt(13).on(RX((k * 90 + 20) * D2R) * aim({-337, 112, 0}, {-1, 0, 0})));
  B.moving("Drive plate", "Every E-Gas was an automatic. The torque converter bolts to this thin plate.", steel, fp, Move::Crank);
  B.moving("Starter ring gear", "The starter motor's pinion throws into these teeth.", forged, gear(136, 147, 153, 11).on(facing(-334)), Move::Crank, 0, 20);

  Soup hb = roller({{0, 0}, {34, 0}, {34, 8}, {58, 10}, {60, 3}, {76, 3}}, {386, 0, 0}, 80);
  Poly gv = {{76, 0}};
  for (int k = 0; k < 6; k++) { gv.push_back({78, 2 + k * 4.4f}); gv.push_back({75, 4.2f + k * 4.4f}); }
  for (Vec2 v : {Vec2{78, 29}, Vec2{70, 30}, Vec2{64, 20}, Vec2{40, 18}, Vec2{34, 26}, Vec2{0, 26}}) gv.push_back(v);
  hb.add(roller(gv, {389, 0, 0}, 80));
  B.moving("Crank pulley", "Two pieces with rubber between them, which soaks up twisting in the long crankshaft.", black, hb, Move::Crank);
  B.moving("Pulley bolt", "145 Nm in Ford's manual.", steel, bolt(27, 14).on(aim({415, 0, 0}, {1, 0, 0})), Move::Crank);
}

void valvetrain(Builder& B) {
  const Soup spr = spring(11.2f, 1.9f, 38, 6), ret = lathe({{3.1f, 0}, {7, -2}, {9, 0}, {13.5f, 0.5f}, {13.5f, 3}, {8, 5}, {6, 7}, {3.1f, 7}}, 32);
  // follower, drawn from the ball it pivots on: the valve is at z = -37 and the roller halfway along
  Soup fl, rl = axle(8.5f, -4.6f, 4.6f, 0.8f, 30).on(T(0, 6, -kArm + kRollV));
  const Poly side = roundCorners({{-41, -3}, {-41, 2}, {-30, 9}, {-20, 11}, {-10, 9}, {-1, 7}, {6, 3}, {6, -5}, {-6, -6}, {-12, -2}, {-26, -2}, {-34, -4}}, 2, 3);
  for (float d : {-1.f, 1.f}) fl.add(extrudeX(side, d * 7.3f - 1.5f, d * 7.3f + 1.5f, 0.4f));
  fl.add(box({0, -1, 0}, {15, 8, 12}, 3)); fl.add(box({0, 1.5f, -kArm}, {15, 5, 10}, 2));
  Soup adj, caps, cb;
  for (int e = 0; e < 2; e++) {
    const bool ex = e; const Vec3 C = camAt(ex); const float s = sgn(ex);
    Soup cam = axle(13, -318, kChainX - 14, 1, 28);
    for (int k = 0; k < 7; k++) {
      const float x = k == 0 ? 304.f : k == 6 ? -306.f : mainX(k);
      cam.add(axle(15, x - 10, x + 10));
      caps.add(box({x, C.y + 11, C.z}, {15, 26, 46}, 4)); for (float z : {-17.f, 17.f}) cb.add(bolt(9, 6).on(T(x, C.y + 24, C.z + z)));
    }
    for (int c = 0; c < 6; c++) for (int k = e * 2; k < e * 2 + 2; k++) {
      const float turn = kPiF + s * kB + (float)((sim::kFireAt[c] + (ex ? sim::kExPeak : sim::kInPeak)) / 2) * D2R;
      cam.add(extrude(camLobe(ex, kBase, kRatio), 12, 0.6f).on(RX(turn) * facing(valveX(c, k) + 6)));
    }
    B.moving(ex ? "Exhaust camshaft" : "Intake camshaft", "Hollow, and turning at half the speed of the crank. The computer can slide its timing while you drive.", journal, cam, Move::Cam, e, 24);
    Soup ph = roller({{0, 0}, {30, 0}, {50, 1}, {53, 4}, {53, 9}}, {kChainX - 15, 0, 0}, 72); ph.add(gear(48, 58, 63.6f, 8).on(facing(kChainX + 4)));
    ph.add(roller({{53, 0}, {53, 13}, {50, 16}, {24, 17}, {22, 13}, {0, 13}}, {kChainX + 4, 0, 0}, 72));
    for (int k = 0; k < 5; k++) ph.add(bolt(9, 6).on(RX(k * 72 * D2R) * aim({kChainX + 20, 40, 0}, {1, 0, 0})));
    B.moving("Variable cam timing", "Oil pressure inside this drum twists the camshaft against its sprocket. Both cams slide back together: forward for idle and pulling power, later as the revs climb.", steel, ph, Move::Cam, 2 + e, 20);
    B.moving("Cam bolt", "", forged, bolt(20, 12).on(aim({kChainX + 17, 0, 0}, {1, 0, 0})), Move::Cam, e);
    for (int c = 0; c < 6; c++) for (int k = e * 2; k < e * 2 + 2; k++) {
      const int id = c * 4 + k; const Vec3 q = seat(c, k), a = axisOf(ex);
      Material vm = ex ? steel : journal; if (ex) vm.color = {0.50f, 0.43f, 0.37f};
      B.moving(ex ? "Exhaust valve" : "Intake valve", ex ? "32 mm across, two for each cylinder, and hardened for LPG." : "35 mm across, two for each cylinder. It opens 11 mm.", vm, makeValve(valveR(ex), 3, kTip).on(aim(q, a)), Move::Valve, id);
      B.moving("Valve spring", "", steel, spr, Move::Spring, id);
      B.moving("Spring retainer", "", zinc, ret.on(aim(q + a * 87.5f, a)), Move::Retainer, id);
      const Mat4 turnTo = along(ex, {});
      B.moving("Roller follower", "Rolls on the cam instead of rubbing, to save fuel. It pivots at one end and pushes the valve with the other, so the valve moves twice as far as the cam does.", forged, fl.on(turnTo), Move::Rocker, id);
      B.moving("Follower roller", "", journal, rl.on(turnTo), Move::Rocker, id);
      const Vec3 pv = q + a * (kTip - 1) + outOf(ex) * kArm;
      adj.add(cyl(5, 8, 2.5f, 20).on(aim(pv - a * 6, a))); adj.add(cyl(7, 42, 1, 24).on(aim(pv - a * 46, a)));
    }
  }
  B.add("Hydraulic adjusters", "Oil pressure takes up the slack, so there are no valve gaps to set. A tick on a cold start is usually one of these filling with oil.", steel, adj).inside = true;
  B.add("Camshaft bearing caps", "", satinAlloy, caps).inside = true; B.add("Camshaft cap bolts", "", zinc, cb).inside = true;
  Soup ks = gear(24, 28, 33.4f, 8).on(facing(kChainX + 4)); ks.add(roller({{0, 0}, {48, 0}, {50, 1.5f}, {48, 3}, {0, 3}}, {kChainX + 9, 0, 0}, 64));
  for (int k = 0; k < 35; k++) ks.add(box({kChainX + 10.5f, 52, 0}, {3, 6, 5}, 0.5f).on(RX(k * 10 * D2R)));
  B.moving("Crank sprocket and timing wheel", "The computer reads the teeth on the outer wheel to know exactly where the crank is.", steel, ks, Move::Crank, 0, 20);
  const Vec3 ci = camAt(false), ce = camAt(true);
  chainOn(B, loopPath({{{0, 0}, kCrankSp}, {{ce.z, ce.y}, 2 * kCrankSp}, {{ci.z, ci.y}, 2 * kCrankSp}}, 40), 8, 1, "One long chain from the crank up to both camshafts. Unlike a belt it isn't replaced on a schedule, but clean oil is what keeps it alive.");
  // guides that stop the long runs whipping about
  Soup fixed, arm;
  for (float s : {-1.f, 1.f}) {
    const Vec2 d = norm(Vec2{ce.z, ce.y}); const float tilt = std::asin(kCrankSp / len(Vec2{ce.z, ce.y}));
    const Vec2 n{std::cos(-tilt) * d.y + std::sin(tilt) * -d.x, -(std::cos(tilt) * d.x + std::sin(tilt) * d.y)};
    const Vec2 a = n * kCrankSp, b = Vec2{ce.z, ce.y} + n * (2 * kCrankSp);
    Poly g; const float t0 = 0.17f, t1 = 0.80f;
    for (int k = 0; k <= 14; k++) { float t = lerp(t0, t1, k / 14.f); g.push_back(a + (b - a) * t + n * 4.6f); }
    for (int k = 14; k >= 0; k--) { float t = lerp(t0, t1, k / 14.f); g.push_back(a + (b - a) * t + n * (9.5f + (s > 0 ? 3.f : 2.f) * std::sin(kPiF * k / 14))); }
    if (s < 0) for (Vec2& v : g) v.x = -v.x;
    (s > 0 ? arm : fixed).add(extrude(g, 13, 0.8f).on(facing(kChainX + 6.5f)).orient());
  }
  B.add("Timing chain guide", "Fixed. The pulling side of the chain runs along it.", guideM, fixed);
  B.add("Timing chain tensioner arm", "Oil pressure pushes this against the slack side of the chain. A rattle for a few seconds after starting is a sign that it, or the chain, is worn.", guideM, arm);
  Soup op = roller({{0, 0}, {62, 0}, {64, 3}, {64, 12}, {60, 15}, {0, 15}}, {323, 0, 0}, 64);
  B.add("Oil pump", "Turned directly by the crank, right behind the timing chain.", castAlloy, op).shell = true;
}

void intake(Builder& B) {
  const float pz = -205, py = 330;
  auto shift = [](int c) { return cylX(c) + (c < 3 ? 16.f : -16.f); };
  Soup man, flange, bolts, ribs;
  for (float s : {1.f, -1.f}) {                                              // two chambers, each feeding three cylinders
    man.add(roller({{0, 0}, {30, 0}, {44, 9}, {46, 16}, {46, 262}, {44, 270}, {30, 278}, {0, 278}}, {s > 0 ? 34.f : -312.f, py, pz}, 56));
  }
  man.add(axle(34, -40, 40, 1, 44).on(T(0, py, pz)));
  for (int c = 0; c < 6; c++) {
    const float x = cylX(c), q = shift(c);
    man.add(tubeR(smooth({{x, kPortY, -98}, {x, kPortY - 3, -124}, {lerp(x, q, 0.6f), 264, -168}, {q, 266, -218}, {q, 292, -262}, {q, 340, -276}, {q, 384, -248}, {q, 398, -204}, {q, 380, -166}, {q, 346, -160}, {q, 330, -178}}, 9), [](float t) { return 24 - 2.5f * t; }, 28));
    flange.add(extrude(rrect(84, 58, 14), 11, 2).on(aim({x, kPortY, -100}, {0, 0, -1}) * RX(-kPiF / 2)));
    for (float d : {-1.f, 1.f}) bolts.add(bolt(12, 9).on(aim({x + d * 34, kPortY + d * 17, -111}, {0, 0, -1})));
  }
  flange.add(box({0, 252, -106}, {596, 9, 11}, 3));
  B.add("Intake manifold", "Alloy. Later petrol Falcons have a plastic one, and Ford warns that those are not safe to run on gas.", castAlloy, man); B.add("Intake manifold", "", castAlloy, flange); B.add("Intake manifold bolts", "", zinc, bolts);
  // vacuum can and rod that work the flaps
  Soup vc = lathe({{0, 0}, {20, 0}, {30, 6}, {32, 14}, {30, 22}, {20, 30}, {0, 32}}, 40).on(aim({0, 398, -176}, {0, 1, -0.2f})), rod = axle(3, -262, 262, 0.6f, 14).on(T(0, 414, -222));
  for (int c = 0; c < 6; c++) rod.add(box({shift(c), 408, -219}, {7, 16, 8}, 2));
  B.add("Manifold flap actuator", "Works flaps in the manifold that change the length of the air's path: long for pulling power, short for high revs.", black, vc); B.add("Manifold flap actuator", "", zinc, rod);
  // throttle body, then the gas mixer, then the air duct
  const Vec3 dir = norm(Vec3{0, 0.10f, -1});
  const Mat4 at = aim({0, py, pz - 28}, dir);
  Soup tb = lathe({{0, 0}, {39, 0}, {39, 30}, {50, 32}, {50, 40}, {41, 43}, {41, 78}, {48, 80}, {48, 88}, {0, 88}}, 52).on(at);
  B.add("Throttle body", "There is no cable. A sensor on the pedal tells a small motor how far to open this.", alloy, tb);
  B.add("Throttle motor", "", plastic, box({0, 60, 0}, {36, 40, 84}, 8, 3).on(at * T(48, 0, 0)));
  const Mat4 mx = at * T(0, 88, 0);
  Soup m = lathe({{0, 0}, {49, 0}, {49, 7}, {43, 9}, {43, 36}, {48, 38}, {48, 45}, {0, 45}}, 52).on(mx);
  m.add(cyl(14, 30, 2, 28).on(mx * aim({-38, 22, 0}, {-1, 0, 0}))); for (int k = 0; k < 4; k++) m.add(bolt(9, 6).on(mx * RY((k * 90 + 45) * D2R) * T(45.5f, 6, 0)));
  B.add("Gas mixer", "This is what makes it an E-Gas. Air rushing through a narrow throat draws the gas in, a bit like a carburettor, so there are no fuel injectors at all.", brass, m);
  const Vec3 e = mulP(mx, {0, 44, 0});
  Path dp = smooth({e, e + dir * 26, e + Vec3{16, 34, -44}, e + Vec3{60, 78, -46}, e + Vec3{130, 100, -26}, e + Vec3{215, 100, 6}, e + Vec3{300, 86, 40}}, 12);
  Soup duct = tubeR(dp, [](float t) { return t > 0.30f && t < 0.58f ? 44 + 3.4f * std::sin(t * 260) : 44.f; }, 32, false);
  duct.add(tubeR(dp, [](float) { return 40.f; }, 32, false).flip());
  B.add("Air intake duct", "Leads to the air cleaner in the front corner of the engine bay.", rubber, duct);
  B.add("Hose clamps", "", zinc, ringCyl(46.5f, 43, 10, 1, 48).on(mx * T(0, 43, 0)));

  // converter, on its own post
  const Vec3 k0{-214, 214, -392};
  const Mat4 cv = aim(k0, {0, 0, -1});
  Soup con = lathe({{0, 0}, {60, 0}, {66, 5}, {66, 20}, {73, 22}, {73, 30}, {66, 32}, {66, 54}, {58, 62}, {30, 65}, {28, 72}, {0, 73}}, 64).on(cv), cbs;
  for (int k = 0; k < 8; k++) cbs.add(bolt(9, 6).on(cv * RY(k * 45 * D2R) * T(56, 60, 0)));
  con.add(cyl(17, 34, 3, 28).on(T(k0 + Vec3{18, 58, -26}))); con.add(cyl(10, 30, 2, 20).on(aim(k0 + Vec3{-60, -20, -26}, {-1, 0, 0}))); con.add(cyl(10, 30, 2, 20).on(aim(k0 + Vec3{-60, 20, -26}, {-1, 0, 0})));
  auto still = [&](const char* n, const char* note, Material mt, const Soup& s) { B.add(n, note, mt, s).stand = true; };
  still("LPG converter", "LPG arrives from the tank as a liquid and this turns it into gas. That makes it freezing cold, so hot water from the engine runs through it. In the car it bolts to the body.", alloy, con);
  still("LPG converter", "", zinc, cbs);
  Soup lk = box(k0 + Vec3{72, -34, -30}, {38, 34, 34}, 5); lk.add(cyl(17, 40, 3, 32).on(T(k0 + Vec3{72, -18, -30})));
  still("Gas lock-off valve", "Shuts off the gas whenever the engine isn't running. Leave work on the gas system to a licensed LPG mechanic.", brass, lk);
  still("Gas line", "Liquid LPG from the tank. A wagon's holds 116 litres.", zinc, tube(smooth({k0 + Vec3{72, -50, -30}, k0 + Vec3{72, -120, -30}, k0 + Vec3{60, -260, -20}, {-330, kFloorY + 24, -400}, {-520, kFloorY + 14, -400}}, 10), 5, 14));
  Soup post = steelBeam({k0.x, kFloorY, k0.z + 14}, {k0.x, k0.y + 40, k0.z + 14}, 24); post.add(box({k0.x, kFloorY + 6, k0.z + 14}, {180, 12, 130}, 3));
  still("Display post", "", black, post);
  const Vec3 mp = mulP(mx, {-66, 22, 0});
  B.add("Gas hose", "Carries the gas from the converter to the mixer.", rubber, tube(smooth({k0 + Vec3{18, 86, -26}, k0 + Vec3{24, 124, -28}, {-150, mp.y + 6, mp.z - 8}, {-108, mp.y, mp.z}, mp}, 12), 17, 24));
  Soup wh;
  for (float d : {-20.f, 20.f}) wh.add(tube(smooth({k0 + Vec3{-88, d, -26}, k0 + Vec3{-122, d, -14}, {-352, 214 + d * 1.2f, -320}, {-340, 206 + d * 1.4f, -200}, {-330, 196 + d * 1.6f, -92}}, 12), 11, 18));
  B.add("Heater hoses", "Hot water for the converter. A gas car that runs out of coolant ices up and stalls.", rubber, wh);
}

void exhaust(Builder& B) {
  Soup man, fl, bolts;
  for (int c = 0; c < 6; c++) {
    fl.add(extrude(rrect(80, 52, 14), 10, 1.5f).on(T(cylX(c), kPortY, 100)));
    for (float d : {-1.f, 1.f}) bolts.add(bolt(14, 10).on(aim({cylX(c) + d * 32, kPortY + d * 15, 110}, {0, 0, 1})));
  }
  const float y0 = kPortY;
  auto run = [&](std::vector<Vec3> p, float r0, float r1) { man.add(tubeR(smooth(p, 9), [=](float t) { return lerp(r0, r1, t); }, 26)); };
  // front three sweep back to a slip joint, the back three meet them at the outlet
  run({{cylX(0), y0, 104}, {cylX(0) - 6, y0 - 3, 130}, {cylX(0) - 42, y0 - 16, 154}, {150, 236, 164}, {80, 218, 168}, {8, 206, 168}}, 20, 24);
  run({{cylX(1), y0, 104}, {cylX(1) - 5, y0 - 4, 128}, {cylX(1) - 30, y0 - 20, 150}, {86, 230, 160}, {40, 214, 166}}, 20, 22);
  run({{cylX(2), y0, 104}, {cylX(2) - 5, y0 - 5, 128}, {cylX(2) - 24, y0 - 28, 150}, {8, 222, 162}, {-16, 204, 167}}, 20, 22);
  run({{8, 206, 168}, {-50, 196, 168}, {-104, 182, 168}, {-146, 160, 168}, {-164, 130, 168}}, 25, 29);
  run({{cylX(3), y0, 104}, {cylX(3) - 5, y0 - 5, 128}, {cylX(3) - 24, y0 - 30, 150}, {-100, 212, 160}, {-124, 184, 167}}, 20, 22);
  run({{cylX(4), y0, 104}, {cylX(4), y0 - 6, 128}, {cylX(4) - 3, y0 - 34, 152}, {-159, 204, 164}, {-162, 168, 168}}, 20, 23);
  run({{cylX(5), y0, 104}, {cylX(5) + 5, y0 - 4, 128}, {cylX(5) + 26, y0 - 26, 152}, {-206, 212, 162}, {-180, 172, 168}}, 20, 23);
  man.add(roller({{0, 0}, {30, 0}, {32, 3}, {32, 21}, {30, 24}, {0, 24}}, {-6, 208, 168}, 40));
  man.add(extrude(rrect(104, 78, 24), 11, 2).on(aim({-165, 122, 168}, {0, 1, 0}) * RX(-kPiF / 2)));
  Material iron2{{0.30f, 0.25f, 0.22f}, 1, 0.58f, CastAlloy, {0.5f, 0.5f, 0.5f}};
  { Part& p = B.add("Exhaust manifold", "Cast in two halves that slide together in the middle, because a manifold this long grows as it heats up. Use new nuts and gaskets every time.", iron2, man); p.hot = p.shell = true; }
  B.add("Exhaust manifold flanges", "", iron2, fl).shell = true; B.add("Exhaust manifold nuts", "27 Nm in Ford's manual, a little at a time.", zinc, bolts).shell = true;
  Soup ox = cyl(9, 40, 2, 20).on(aim({-190, 168, 190}, {-0.3f, 0.2f, 1})); ox.add(bolt(20, 12).on(aim({-190, 168, 186}, {-0.3f, 0.2f, 1})));
  B.add("Oxygen sensor", "Tastes the exhaust so the computer can trim the gas mixture.", steel, ox).shell = true;

  Material alz = zinc; alz.color = {0.55f, 0.55f, 0.56f}; alz.rough = 0.45f;
  auto part = [&](const char* n, const char* note, Material m, const Soup& s) -> Part& { Part& q = B.add(n, note, m, s); q.muffler = q.shell = true; return q; };
  Soup pp = extrude(rrect(102, 76, 24), 9, 1.5f).on(aim({-165, 112, 168}, {0, 1, 0}) * RX(-kPiF / 2));
  pp.add(tube(smooth({{-165, 112, 168}, {-168, 60, 172}, {-180, -20, 176}, {-214, -86, 172}, {-272, -120, 160}, {-344, -126, 152}}, 10), 28, 28));
  pp.add(tube({{-560, -126, 150}, {-690, -126, 146}}, 27, 28)); pp.add(tube({{-950, -126, 142}, {-1010, -126, 142}}, 26, 28));
  part("Exhaust pipe", "", extractor, pp).hot = true;
  part("Catalytic converter", "Cleans up what is left. LPG burns cleaner than petrol to begin with.", alz, lathe({{0, 0}, {29, 0}, {58, 30}, {60, 34}, {60, 186}, {58, 190}, {28, 220}, {0, 220}}, 60).on(aim({-340, -126, 152}, {-1, 0, 0})));
  Poly ov = roundCorners({{-92, -58}, {92, -58}, {92, 58}, {-92, 58}}, 46, 12);
  Soup mf = extrude(ov, 270, 12, 4).on(facing(-684) * T(144, -126, 0)).orient();
  for (float x : {-712.f, -900.f}) mf.add(extrude(inset(ov, -2), 8, 2.5f).on(facing(x) * T(144, -126, 0)).orient());
  part("Muffler", "Switch to open pipes to take the whole exhaust off behind the manifold.", alz, mf);
  auto tl = [](float r) { return tube(smooth({{-1004, -126, 142}, {-1070, -124, 142}, {-1130, -132, 142}, {-1190, -146, 142}}, 9), r, 28, false); };
  Soup tail = tl(25); tail.add(tl(23).flip()); part("Tailpipe", "", alz, tail);
  Soup hang; for (float x : {-450.f, -820.f}) { hang.add(box({x, -380, 146}, {26, 336, 26}, 3)); hang.add(box({x, -198, 146}, {30, 14, 160}, 4)); hang.add(box({x, kFloorY + 6, 146}, {60, 12, 240}, 3)); }
  part("Exhaust stand", "", black, hang).stand = true;
}

void frontAndSides(Builder& B) {
  auto pulley = [&](const Wheel& w, float hub) {
    const float r = std::fabs(w.r);
    Poly q = {{0, 0}, {hub, 0}, {hub, 6}, {r - 10, 6}, {r - 7, 0}, {r - 1, 0}};
    if (w.r > 0) for (int k = 0; k < 6; k++) { q.push_back({r + 0.5f, 2 + k * 4.4f}); q.push_back({r - 2.2f, 4.2f + k * 4.4f}); }
    for (Vec2 v : {Vec2{r, 28}, Vec2{r - 7, 28}, Vec2{r - 10, 16}, Vec2{hub, 14}, Vec2{hub - 3, 20}, Vec2{0, 20}}) q.push_back(v);
    return roller(q, {kBeltX - 14, 0, 0}, 72);
  };
  auto turning = [&](const char* n, const char* note, const Wheel& w, int idx, Material m) {
    Soup s = pulley(w, std::min(20.f, std::fabs(w.r) - 14)); s.add(bolt(14, 9).on(aim({kBeltX + 5, 0, 0}, {1, 0, 0})));
    if (std::fabs(w.r) > 45) for (int k = 0; k < 5; k++) s.add(box({kBeltX - 4, (std::fabs(w.r) + 8) / 2, 0}, {9, std::fabs(w.r) - 22, 9}, 3).on(RX(k * 72 * D2R)));
    Part& q = B.add(n, note, m, s); q.move = Move::Accessory; q.idx = idx; q.shell = q.noCap = w.z > 0;
  };
  turning("Water pump pulley", "", waterP, 0, black); turning("Idler pulley", "A squeal or rumble from the front of the engine is often one of these.", idleA, 1, plastic); turning("Idler pulley", "", idleB, 2, plastic);
  turning("Belt tensioner", "", tensP, 3, plastic); turning("Compressor pulley", "", acP, 4, black);
  std::vector<Pulley> run; for (const Wheel& w : {crankP, altP, idleA, waterP, idleB, tensP, acP}) run.push_back({{w.z, w.y}, w.r});
  B.add("Drive belt", "One long belt drives everything on the front. Draw its path before you take it off.", rubber, beltSoup(loopPath(run, 24), kBeltX, 12, 2.5f, 2)).shell = true;

  Soup wp = roller({{0, 0}, {52, 0}, {56, 5}, {54, 40}, {34, 50}, {24, 62}, {0, 62}}, {326, waterP.y, waterP.z}, 56);
  wp.add(tubeR(smooth({{352, waterP.y - 6, waterP.z + 20}, {352, waterP.y - 2, waterP.z + 62}, {356, waterP.y + 4, waterP.z + 104}}, 8), [](float) { return 22.f; }, 26)); wp.add(box({332, 120, 100}, {40, 74, 46}, 8));
  for (int k = 0; k < 4; k++) wp.add(bolt(12, 8).on(RX((k * 90 + 30) * D2R).col(1).y > -2 ? T(0, waterP.y, waterP.z) * RX((k * 90 + 30) * D2R) * aim({364, 46, 0}, {1, 0, 0}) : Mat4{}));
  B.add("Water pump", "If it drips from the small hole underneath, the seal has gone and the whole pump is replaced.", castAlloy, wp).shell = true;
  B.add("Bottom radiator hose", "", rubber, tubeR(smooth({{355, waterP.y + 3, waterP.z + 92}, {364, waterP.y + 6, waterP.z + 126}, {396, waterP.y - 14, waterP.z + 146}, {440, waterP.y - 40, waterP.z + 150}}, 10), [](float) { return 25.f; }, 26, false)).shell = true;
  Soup th = box({306, 268, -122}, {34, 50, 46}, 9, 3); th.add(tubeR(smooth({{310, 272, -132}, {324, 274, -158}, {350, 274, -184}, {376, 270, -196}}, 8), [](float) { return 20.f; }, 24));
  B.add("Thermostat housing", "", castAlloy, th);
  B.add("Top radiator hose", "", rubber, tubeR(smooth({{368, 271, -193}, {400, 264, -206}, {432, 240, -216}, {456, 204, -218}}, 10), [](float) { return 23.f; }, 26, false));

  AltSet a = makeAlternator({kBeltX - 65, altP.y, altP.z});
  a.body.add(box({316, 40, 138}, {70, 26, 78}, 7)); a.body.add(box({316, -34, 140}, {60, 24, 80}, 7));
  B.add("Alternator", "", alloy, a.body).shell = true; B.add("Alternator", "", forged, a.band).shell = true;
  { Soup pl = a.pulley.on(S(1, 0.76f, 0.76f)); Part& q = B.add("Alternator pulley", "", zinc, pl); q.move = Move::Alternator; q.shell = q.noCap = true; }
  Soup ac = roller({{0, 0}, {40, 0}, {52, 8}, {54, 16}, {54, 128}, {50, 140}, {0, 144}}, {246, acP.y, acP.z});
  for (int k = 0; k < 6; k++) ac.add(box({316, 0, 0}, {120, 7, 10}, 2.5f).on(T(0, acP.y, acP.z) * RX(k * 60 * D2R) * T(0, 54, 0))); ac.add(box({306, 60, -124}, {92, 60, 50}, 7));
  B.add("Air conditioning compressor", "", castAlloy, ac);
  Soup ta = box({380, (tensP.y + 222) / 2, tensP.z - 2}, {16, 92, 28}, 7); ta.add(axle(30, 374, 396, 3).on(T(0, 218, tensP.z)));
  B.add("Belt tensioner", "A spring keeps the belt tight, so there is nothing to adjust.", castAlloy, ta);

  // low on the left: oil filter, starter and dipstick
  Material fil{{0.20f, 0.21f, 0.23f}, 0, 0.30f, Plain, {0.6f, 0.6f, 0.6f}};
  const Vec3 fd = norm(Vec3{0, -0.42f, -0.91f}), f0 = Vec3{196, 62, -98} + fd * 22;
  Soup f = lathe({{0, 0}, {36, 1}, {39, 6}, {39, 88}, {35, 97}, {0, 99}}, 56); for (int k = 0; k < 14; k++) f.add(box({38, 86, 0}, {4, 20, 7}, 1.5f).on(RY(k * 360 / 14.f * D2R)));
  B.add("Oil filter", "Spin it on by hand until the rubber touches, then another three quarters of a turn.", fil, f.on(aim(f0, fd)));
  Soup sm = lathe({{0, 0}, {30, 0}, {39, 6}, {39, 116}, {35, 122}, {30, 134}, {0, 134}}, 40).on(aim({-184, 20, -146}, {-1, 0, 0})); sm.add(cyl(20, 78, 4, 32).on(aim({-208, 66, -146}, {-1, 0, 0}))); sm.add(box({-306, 24, -140}, {18, 92, 88}, 8));
  B.add("Starter motor", "", black, sm);
  B.add("Dipstick tube", "", zinc, tube(smooth({{250, 14, -116}, {252, 120, -118}, {256, 220, -128}, {330, 310, -150}, {334, 372, -152}}, 10), 5, 14));
  Soup dh = tube(smooth({{334, 372, -152}, {334, 388, -152}, {334, 402, -162}, {334, 412, -152}, {334, 402, -142}, {334, 390, -150}}, 8), 3, 12); dh.add(cyl(8, 14, 2, 20).on(T(334, 368, -152)));
  B.add("Dipstick", "About 6.8 litres with a new filter in Ford's 2008 manual. The gas engine was specified for 15W-40, which is thicker than the petrol engine's oil.", Material{{0.75f, 0.42f, 0.02f}, 0, 0.35f, Plain, {}}, dh);
}

void underneath(Builder& B) {
  const Poly o = roundCorners({{322, -11}, {322, -66}, {300, -86}, {286, -178}, {-40, -182}, {-92, -106}, {-322, -102}, {-322, -11}}, 14, 5);
  auto mid = [](const Soup& e, float w) { return e.on(T(0, 0, -w / 2)); };
  auto noTop = [](const Soup& q, float y) { return without(q, [y](Vec3 a, Vec3 b, Vec3 c) { return a.y > y && b.y > y && c.y > y; }); };
  Soup w = mid(extrude(o, 214, 8, 3), 214), n = mid(extrude(inset(o, 4), 206, 6, 3), 206).orient().flip(), rib;
  for (float z : {-1.f, 1.f}) {
    for (int k = 0; k < 13; k++) { const float x = 300 - k * 50.f, lo = x > 290 ? -78.f : x < -92 ? -96.f : x < -40 ? -150.f : -170.f; rib.add(box({x, (lo - 14) / 2, z * 107}, {8, -14 - lo, 9}, 2.5f)); }
    rib.add(box({0, -62, z * 107}, {620, 8, 8}, 2.5f)); rib.add(box({124, -120, z * 107}, {330, 8, 8}, 2.5f)); rib.add(box({0, -15, z * 113}, {644, 9, 18}, 2));
  }
  w = without(w, [](Vec3 a, Vec3 b, Vec3 c) { return a.y > -11.1f && b.y > -11.1f && c.y > -11.1f && std::fabs(a.z) < 99 && std::fabs(b.z) < 99 && std::fabs(c.z) < 99; });
  Soup s = noTop(w, -11.4f), solid = mid(extrude(o, 214, 8, 3), 214); solid.add(n); s.add(rib); solid.add(rib);
  Part& p = B.add("Sump", "Cast alloy, and more than an oil pan: the main bearing caps bolt to it sideways, which stiffens the whole engine.", castAlloy, s); p.shell = p.hasSolid = true; p.solid = bake(solid);
  Part& q = B.add("Sump", "", castAlloy, noTop(n, -15.4f)); q.shell = q.noCap = true;
  Soup cross, sb;
  for (int k = 1; k < 6; k++) for (float z : {-1.f, 1.f}) cross.add(bolt(14, 9).on(aim({mainX(k), -24, z * 112}, {0, 0, z})));
  for (int k = 0; k < 11; k++) for (float z : {-1.f, 1.f}) sb.add(bolt(10, 6).on(aim({290 - k * 58.f, -19, z * 116}, {0, -1, 0})));
  sb.add(bolt(21, 11).on(aim({-10, -150, -107}, {0, -0.1f, -1})));
  B.add("Main bearing cross bolts", "These go through the sump into the bearing caps.", steel, cross).shell = true;
  B.add("Sump bolts and drain plug", "The drain plug is 26 Nm in Ford's manual.", zinc, sb).shell = true;
  Material oil{{0.30f, 0.13f, 0.02f}, 0, 0.05f, Liquid, {0.42f, 0.20f, 0.03f}};
  B.add("Engine oil", "About 6.8 litres with a new filter in Ford's 2008 manual.", oil, mid(extrude({{294, -120}, {282, -173}, {-37, -177}, {-76, -120}}, 200, 0), 200)).shell = true;
  Soup pick = tube(smooth({{316, -34, 30}, {286, -66, 24}, {220, -100, 10}, {150, -140, 0}, {126, -158, 0}}, 8), 10, 16); pick.add(lathe({{0, 0}, {34, 0}, {38, 5}, {34, 12}, {9, 18}, {0, 18}}, 32).on(T(124, -172, 0)));
  B.add("Oil pickup", "", forged, pick);

  Poly pl; for (int k = 0; k < 40; k++) { float a = 2 * kPiF * k / 40; pl.push_back({176 * std::cos(a), std::max(-128.f, 176 * std::sin(a) + 4)}); }
  B.add("Rear plate", "The gearbox bolts up behind this.", steel, extrude(pl, 4, 0.6f).on(facing(-323))).shell = true;

  Soup sd, near, cas;
  for (float z : {-1.f, 1.f}) {
    Soup& leg = z > 0 ? near : sd;
    leg.add(steelBeam({60, -470, z * 226}, {60, 36, z * 226})); leg.add(box({60, 40, z * 180}, {80, 16, 124}, 3)); leg.add(box({60, 42, z * 126}, {80, 58, 12}, 3));
    leg.add(steelBeam({-286, -470, z * 226}, {-286, -30, z * 226})); leg.add(box({-286, -34, z * 172}, {50, 16, 140}, 3));
    sd.add(steelBeam({-430, -470, z * 226}, {400, -470, z * 226}));
  }
  for (float x : {60.f, -286.f}) sd.add(steelBeam({x, -470, -226}, {x, -470, 226}));
  for (float x : {-405.f, 375.f}) for (float z : {-226.f, 226.f}) { cas.add(castor({x, kFloorY + 30, z})); sd.add(castorFork(x, z)); }
  B.add("Display stand", "", black, sd).stand = true; { Part& t = B.add("Display stand", "", black, near); t.stand = t.shell = true; } B.add("Castors", "", rubber, cas).stand = true;
}
}  // namespace

Model buildModel() {
  Builder B;
  B.m.parts.reserve(600);
  block(B); head(B); covers(B); bottomEnd(B); valvetrain(B); intake(B); exhaust(B); frontAndSides(B); underneath(B);
  std::vector<std::vector<Vec3>> sp;
  for (int c = 0; c < 6; c++) sp.push_back({{cylX(c), roofY(0) - 5, 0}});
  gasAndSpark(B, R, sp);
  room(B, {0.56f, 0.58f, 0.61f});
  return std::move(B.m);
}

Mat4 partTransform(const Part& p, double th, float, const Model& M) {
  const float t = (float)(th * kPiF / 180);
  const int c = p.idx / 4, k = p.idx % 4; const bool ex = k > 1;
  auto lift = [&] { return (float)sim::valveLift(th - sim::kFireAt[c], !ex) * 1000; };
  switch (p.move) {
    case Move::Crank: return mm(RX(-t));
    case Move::Cam: {                                                       // 0 and 1 the camshafts, 2 and 3 the drums on their ends
      const float late = p.idx < 2 ? (float)(sim::vct.load(std::memory_order_relaxed) * kPiF / 180) : 0;
      return mm(T(camAt(p.idx & 1)) * RX(-(t - late) / 2));
    }
    case Move::Piston: case Move::Rod: {
      float a = (float)((th - sim::kFireAt[p.idx]) * kPiF / 180);
      Mat4 m = T(cylX(p.idx), kDeck - 0.6f - kCrown - (float)sim::pistonFromTdc(a) * 1000, 0);
      if (p.move == Move::Rod) m = m * RX(std::asin(kThrow * std::sin(a) / kRodL));
      return mm(m);
    }
    case Move::Valve: case Move::Retainer: return mm(T(axisOf(ex) * -lift()));
    case Move::Spring: return mm(aim(seat(c, k), axisOf(ex)) * T(0, 49.5f, 0) * S(1, 1 - lift() / 38, 1));
    case Move::Rocker: return mm(T(seat(c, k) + axisOf(ex) * (kTip - 1) + outOf(ex) * kArm) * RX(-sgn(ex) * std::atan(lift() / kArm)));
    case Move::Chain: return chainAt(M, p.idx, th, kCrankSp, kChainX);
    case Move::Alternator: return mm(T(kBeltX - 65, altP.y, altP.z) * RX(-t * crankP.r / altP.r));
    case Move::Accessory: { const Wheel w[5] = {waterP, idleA, idleB, tensP, acP}; const Wheel& q = w[p.idx]; return mm(T(0, q.y, q.z) * RX(-t * crankP.r / q.r)); }
    case Move::Gas: {
      float a = (float)((th - sim::kFireAt[p.idx]) * kPiF / 180), y = kDeck - 0.4f - (float)sim::pistonFromTdc(a) * 1000;
      return mm(T(cylX(p.idx), y, 0) * S(1, std::max(3.f, kDeck + 5 - y), 1));
    }
    default: return Mat4{};
  }
}
#endif
