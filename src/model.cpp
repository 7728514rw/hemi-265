// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// The Chrysler sixes: 265 E49 and standard 245.
#include "spec.hpp"
#if !defined(ENGINE_MGB) && !defined(ENGINE_CLK) && !defined(ENGINE_BA)
#include "kit.hpp"
using namespace kit;

namespace {
std::vector<float> boreX() {
  std::vector<float> v;
  for (int i = 0; i < 6; i++) v.push_back(cylX(i));
  return v;
}
const float kBoreR = either(49.65f, 47.75f), kBoreK = either(1.f, 95.5f / 99.31f);   // bore, and its size next to the 265
const float kRise = kPinToCrown - 40.4f;                                          // how much taller the 245 piston stands above its pin

void block(Builder& B) {
  const float x0 = -348, x1 = 348, cavTop = 95;
  Poly outer = {{-118, -50}, {-92, -50}, {-90, 30}, {-78, cavTop}, {78, cavTop}, {90, 30}, {92, -50}, {118, -50},
                {118, -38}, {106, -33}, {107, 44}, {115, 62}, {116, 140}, {111, 160}, {101, 170}, {101, 233}, {105, 237}, {105, kDeck},
                {-86, kDeck}, {-86, 237}, {-82, 233}, {-82, 108}, {-92, 88}, {-104, 62}, {-106, -33}, {-118, -38}};
  Soup s, in, bores, all = skin(outer, x0, x1, {kDeck, cavTop});
  for (size_t i = 0; i < all.p.size(); i += 3) {
    Vec3 a = all.p[i], b = all.p[i + 1], c = all.p[i + 2];
    bool end = std::fabs(a.x - b.x) < 0.1f && std::fabs(b.x - c.x) < 0.1f;
    auto inC = [&](Vec3 v) { return std::fabs(v.z) < 92.1f && v.y < cavTop + 0.1f; };
    (!end && inC(a) && inC(b) && inC(c) ? in : s).tri(a, b, c);
  }
  s.add(holedPlate(x0, x1, -86, 105, kDeck, boreX(), kBoreR, 56));
  in.add(holedPlate(x0, x1, -78, 78, cavTop, boreX(), kBoreR, 56).flip());
  for (float x : boreX()) bores.add(lathe({{kBoreR, cavTop}, {kBoreR, kDeck}}, 56).flip(), T(x, 0, 0));
  // main bearing webs: one at each end and one between every pair of cylinders
  Poly web = {{-91, -48}, {-90, 30}, {-78, cavTop + 1}, {78, cavTop + 1}, {90, 30}, {91, -48}, {64, -48}, {50, -2}, {33, -2}};
  for (int k = 1; k < 12; k++) web.push_back({33 * std::cos(k * kPiF / 12), -2 + 33 * std::sin(k * kPiF / 12)});
  for (Vec2 v : {Vec2{-33, -2}, Vec2{-50, -2}, Vec2{-64, -48}}) web.push_back(v);
  for (int k = 0; k < 7; k++) {
    float x = (3 - k) * kPitch;
    in.add(extrudeX(web, x - 12, x + 12));
  }
  // cast ribs, bosses and core plugs down the sides
  s.add(box({0, 166, 108}, {690, 9, 16}, 3));
  s.add(box({0, 58, 110}, {690, 8, 16}, 3));
  s.add(box({0, 226, 103}, {690, 8, 8}, 2.5f));
  for (int k = 0; k < 7; k++) {
    float x = (3 - k) * kPitch;
    s.add(box({x, 200, 101}, {13, 62, 11}, 4));
    s.add(box({x, 172, -86}, {13, 122, 14}, 5));
    s.add(box({x, 6, -106}, {15, 78, 11}, 4));
    s.add(box({x, 8, 107}, {14, 74, 10}, 4));
  }
  for (float x : boreX()) s.add(box({x, 168, -82}, {74, 128, 16}, 7.5f, 4));          // bores bulge the manifold side
  s.add(box({-322, 90, 60}, {40, 160, 116}, 8));
  s.add(cyl(23, 66, 4).on(aim({-252, 62, 88}, {0, 0.93f, 0.36f}))); s.add(box({-252, 74, 100}, {58, 40, 36}, 9));                  // distributor boss
  s.add(cyl(46, 14, 3).on(aim({40, 38, 104}, {0, -0.12f, 1})));                      // filter pad
  s.add(box({40, 38, 100}, {96, 86, 22}, 8));
  s.add(box({205, 26, 106}, {74, 56, 22}, 8));                                        // fuel pump pad
  s.add(box({110, -10, 112}, {90, 62, 18}, 6));                                       // engine mounts
  s.add(box({110, -10, -112}, {90, 62, 18}, 6));
  Part& p = B.add("Cylinder block", k245 ? "Thin-wall cast iron. Same family as the 265, with a smaller 3.76 in bore and the same 3.68 in stroke. The engine number is stamped on the right side, on the distributor boss. Later 245s start with D22, D21 or, from a Centura, DF." : "Thin-wall cast iron, designed as Chrysler's US D-engine and finished in Australia. 3.91 in bore, 3.68 in stroke.", red, s);
  p.shell = true; p.hasSolid = true;
  { Soup whole = s; whole.add(in); whole.add(bores); p.solid = bake(whole); }
  Part& pi = B.add("Crankcase", "", bareIron, in); pi.shell = pi.noCap = true;
  Part& pb = B.add("Cylinder bore", k245 ? "3.760 inches across. Factory limits: 0.005 in out of round, 0.010 in taper." : "3.91 inches across. Six of these at 3.68 inches of stroke make 265 cubic inches.", honed, bores); pb.shell = pb.noCap = true;

  Soup plugs, caps, capBolts;
  for (float x : {224.f, 0.f, -224.f}) plugs.add(lathe({{0, 1}, {15, 1}, {17, 5}, {20, 5}, {21, -4}}, 28), aim({x, 92, -94}, {0, 0.1f, -1}));
  for (float x : {168.f, -56.f}) plugs.add(lathe({{0, 1}, {15, 1}, {17, 5}, {20, 5}, {21, -4}}, 28), aim({x, 112, 116}, {0, 0.02f, 1}));
  B.add("Core plugs", "Pressed steel plugs that seal the holes left from casting the water jacket.", zinc, plugs).shell = true;

  Poly cp;
  for (int k = 0; k <= 12; k++) cp.push_back({33 * std::cos(kPiF + k * kPiF / 12), -2 + 33 * std::sin(kPiF + k * kPiF / 12)});
  for (Vec2 v : {Vec2{58, -2}, Vec2{58, -26}, Vec2{38, -50}, Vec2{-38, -50}, Vec2{-58, -26}, Vec2{-58, -2}}) cp.push_back(v);
  for (int k = 0; k < 7; k++) {
    float x = (3 - k) * kPitch;
    caps.add(extrudeX(cp, x - 11, x + 11, 1.2f));
    for (float z : {-46.f, 46.f}) capBolts.add(bolt(15, 10), aim({x, -26 - 7, z}, {0, -1, 0}));
  }
  B.add("Main bearing caps", k245 ? "Seven of them. Bolts: 55 to 60 lb-ft, threads oiled." : "Seven of them, so the crank is held on both sides of every cylinder.", forged, caps).inside = true;
  B.add("Main cap bolts", k245 ? "55 to 60 lb-ft, threads oiled." : "", steel, capBolts).inside = true;
}

struct ValveGeo { Vec3 seat, axis; float r; };
ValveGeo valveGeo(int c, bool ex) {
  float s = ex ? exSide(c) : -exSide(c), off = ex ? 26.2f : 22.4f;
  return {{cylX(c) + s * off, kDeck + 13.5f, 0}, {s * std::sin(kLean * D2R), std::cos(kLean * D2R), 0}, ex ? either(20.3f, 19.05f) : either(24.9f, 23.35f)};
}
Path portPath(int c, bool ex) {
  ValveGeo v = valveGeo(c, ex);
  Vec3 a = v.seat;
  return smooth({a, a + v.axis * 17, a + v.axis * 34 + Vec3{0, 0, -9}, {a.x + v.axis.x * 40, 299, -44}, {a.x + v.axis.x * 26, 302, -90}}, 8);
}
float portX(int c, bool ex) { return portPath(c, ex).back().x; }

void head(Builder& B) {
  const float x0 = -347, x1 = 347, top = 337;
  Poly o = {{-88, kDeck}, {103, kDeck}, {105, 249}, {105, 262}, {98, 276}, {90, 292}, {86, 330}, {90, 333}, {90, top}, {-70, top}, {-70, 332}, {-84, 326}, {-88, 318}};
  Soup s = skin(o, x0, x1, {kDeck});
  s.add(holedPlate(x0, x1, -88, 103, kDeck, boreX(), kBoreR, 56).flip());
  Soup solid = extrudeX(o, x0, x1), in;
  const float H = 24, Rs = (kBoreR * kBoreR + H * H) / (2 * H);   // shallow bowl, about a third of a globe
  for (int c = 0; c < 6; c++) {
    Poly prof;
    for (int k = 0; k <= 22; k++) {
      float r = kBoreR * (1 - k / 22.f);
      prof.push_back({r, kDeck + std::sqrt(Rs * Rs - r * r) - (Rs - H)});
    }
    Soup dome = lathe(prof, 72).flip().on(T(cylX(c), 0, 0));
    Soup closed = dome;
    closed.add(lathe({{0, kDeck}, {kBoreR, kDeck}}, 72).on(T(cylX(c), 0, 0)));   // floor, facing up into it
    closed.orient(); closed.flip();
    solid.add(closed);
    for (size_t i = 0; i < dome.p.size(); i += 3) {
      Vec3 m = (dome.p[i] + dome.p[i + 1] + dome.p[i + 2]) * (1 / 3.f);
      bool hole = false;
      for (bool ex : {false, true}) {
        ValveGeo v = valveGeo(c, ex);
        Vec3 d = m - v.seat;
        if (len(d - v.axis * dot(d, v.axis)) < v.r - 2.2f) hole = true;
      }
      if (!hole) in.tri(dome.p[i], dome.p[i + 1], dome.p[i + 2]);
    }
    for (bool ex : {false, true}) {
      float r = ex ? either(18.0f, 17.0f) : either(22.4f, 21.0f);
      Path pp = portPath(c, ex);
      auto rad = [&](float t) { return r * (1 - 0.10f * std::sin(t * kPiF)); };
      Soup port = tubeR(pp, rad, 28, false);
      in.add(port.flip());
      Soup cp = tubeR(pp, rad, 28, true);
      solid.add(cp.orient().flip());
      s.add(box({pp.back().x, 302, -84}, {ex ? 46.f : 52.f, 52, 12}, 5));
      in.add(lathe({{0, 0}, {r * 0.99f, 0}, {r * 0.99f, 1}, {0, 1}}, 28).on(aim({pp.back().x, 302, -76.5f}, {0, 0, 1})));
    }
  }
  Soup deco;
  for (int k = 0; k < 7; k++) deco.add(box({(3 - k) * kPitch, 303, 88}, {30, 58, 24}, 9));
  for (int c = 0; c < 6; c++) {
    deco.add(cyl(17, 20, 4).on(aim({cylX(c), 279, 82}, {0, 0.62f, 0.78f})));
    for (float dx : {-31.f, 31.f}) deco.add(tube({{cylX(c) + dx, 252, 88}, {cylX(c) + dx, 334, 74}}, 13, 18));
  }
  deco.add(box({0, 329, 80}, {693, 12, 26}, 4));
  s.add(deco); solid.add(deco);
  Part& p = B.add("Cylinder head", k245 ? "Cast iron, held down by 14 bolts. Oil the threads, start from the middle, do them all to 50 lb-ft, then all to 65 and no more." : "Not a true hemisphere: the chamber is about 35% of the top of a globe. Intake and exhaust ports share the passenger side.", red, s);
  p.shell = true; p.solid = bake(solid); p.hasSolid = true;
  Part& pc = B.add("Combustion chamber", "A shallow bowl with the valves leaning 9 degrees each way. This is the 'Hemi' in Hemi Six.", bareIron, in);
  pc.shell = pc.noCap = true;

  Soup seats, guides;
  for (int c = 0; c < 6; c++)
    for (bool ex : {false, true}) {
      ValveGeo v = valveGeo(c, ex);
      seats.add(ringCyl(v.r + 2.2f, v.r - 3.2f, 5, 1, 40), aim(v.seat - v.axis * 0.5f, v.axis));
      guides.add(ringCyl(7.5f, 4.7f, 46, 1, 20), aim(v.seat + v.axis * 38, v.axis));
    }
  B.add("Valve seats", "", steel, seats).inside = true;
  B.add("Valve guides", "", brass, guides).inside = true;
}

// Standard engines: a plain pressed-steel cover, pinched in at every bolt.
void steelCover(Builder& B) {
  const Poly out = {{-66, 338}, {-66, 343}, {-56, 345}, {-54, 392}, {-46, 410}, {-28, 420}, {52, 420}, {73, 410}, {82, 392}, {84, 345}, {95, 343}, {95, 338}};
  auto ring = [&](float x, float gap) {
    float u = std::fabs(std::remainder(x, 112.f)) / 56;                 // 0 at a bolt, 1 over a cylinder
    float in0 = 1 - smoothstepf(0.12f, 0.62f, u);            // the plug side has less room beside the rockers
    float end = 14 * smoothstepf(322, 351, std::fabs(x));
    Path r;
    for (Vec2 v : roundCorners(out, 6, 4)) {
      float up = clampf((v.y - 345) / 22, 0, 1), top = clampf((v.y - 396) / 20, 0, 1), side = v.x > 12 ? 1.f : -1.f;
      float z = v.x - side * ((side > 0 ? 5.5f : 9.f) * in0 * up * (1 - 0.75f * top) + (side > 0 ? 0.5f : 1.f) * end * up + gap), y = v.y - (end * 0.8f + gap) * top - (v.y < 344 ? 0 : gap * 0.2f);
      r.push_back({x, y, z});
    }
    return r;
  };
  std::vector<Path> o, i;
  for (int k = 0; k <= 176; k++) { float x = -352 + k * 4.f; o.push_back(ring(x, 0)); i.push_back(ring(clampf(x, -350, 350), 1.8f)); }
  Soup s = loft(o, true, true), in = loft(i, true, true).orient().flip(), solid = s;
  solid.add(in);
  const char* note = "Plain pressed steel, unlike the finned alloy cover on the hot 265s. Its screws only take 40 lb-in, so go gently.";
  Part& p = B.add("Rocker cover", note, red, s, 50); p.shell = true; p.solid = bake(solid); p.hasSolid = true;
  Soup bolts;
  for (int k = 0; k < 7; k++) for (float z : {-61.f, 89.5f}) bolts.add(bolt(10, 7), T(336 - k * 112.f, 343, z));
  B.add("Cover screws", "40 lb-in. That is inch-pounds, not foot-pounds.", zinc, bolts).shell = true;
  Soup cap = lathe({{0, 0}, {16, 0}, {16, 18}, {31, 20}, {34, 24}, {34, 52}, {31, 58}, {14, 60}, {12, 66}, {0, 66}}, 44);
  B.add("Oil filler and breather", "", black, cap.on(T(292, 418, 10))).shell = true;
  Soup rb = lathe({{0, 0}, {11, 0}, {11, 12}, {14, 13}, {14, 30}, {9, 34}, {0, 34}}, 28);
  B.add("PCV valve", "Lets crankcase fumes back into the manifold to be burnt.", zinc, rb.on(T(-296, 418, 10))).shell = true;
  B.add("Breather hose", "Runs from the PCV valve to the base of the carburettor.", rubber,
        tube(smooth({{-296, 448, 10}, {-292, 462, -10}, {-262, 452, -62}, {-190, 412, -120}, {-96, 366, -150}, {-52, 358, -160}}, 12), 6.5f, 14)).shell = true;
}

void coverAndFront(Builder& B) {
  if (k245) steelCover(B); else {
  // E49 rocker cover: cast alloy with fins running its full length
  const float x0 = -352, x1 = 352;
  Poly out = roundCorners({{-66, 339}, {-66, 347}, {-57, 349}, {-51, 402}, {-34, 424}, {58, 424}, {75, 402}, {81, 349}, {88, 347}, {88, 339}}, 5, 3);
  Poly in = roundCorners({{77, 339}, {70, 400}, {55, 418}, {-31, 418}, {-46, 400}, {-53, 339}}, 5, 3);
  Poly shell = out;
  // outline goes round the outside, back along the inside: one closed C
  shell.insert(shell.end(), in.begin(), in.end());
  Soup s = extrudeX(shell, x0, x1);
  Poly endCap = roundCorners({{-66, 339}, {-66, 347}, {-57, 349}, {-51, 402}, {-34, 424}, {58, 424}, {75, 402}, {81, 349}, {88, 347}, {88, 339}}, 5, 3);
  s.add(extrudeX(endCap, x0 - 1, x0 + 6, 0)); s.add(extrudeX(endCap, x1 - 6, x1 + 1, 0));
  Part& p = B.add("Finned rocker cover", "Cast alloy, only on the performance engines. Ordinary 265s had plain pressed steel.", alloy, s);
  p.shell = true;
  Soup fins, cbolts;
  for (int i = 0; i < 9; i++) {
    float z = -27 + i * 9.9f;
    fins.add(box({-8, 427, z}, {568, 11, 4.2f}, 1.4f));
  }
  for (int i = 0; i < 3; i++) {
    float t = i / 2.f;
    fins.add(box({0, 372 + t * 22, 80.5f - t * 4.2f}, {672, 3.2f, 5}, 1.2f));
    fins.add(box({0, 372 + t * 22, -56.5f + t * 3.6f}, {672, 3.2f, 5}, 1.2f));
  }
  B.add("Finned rocker cover", "Cast alloy, only on the performance engines. Ordinary 265s had plain pressed steel.", polished, fins).shell = true;
  for (int i = 0; i < 7; i++) {
    float x = 336 - i * 112.f;
    for (float z : {-61.f, 84.f}) cbolts.add(bolt(10, 6), T(x, 346, z));
  }
  B.add("Cover bolts", "", zinc, cbolts).shell = true;

  Soup cap = lathe({{0, 0}, {17, 0}, {17, 14}, {35, 14}, {37, 17}, {37, 24}, {35.5f, 26}, {35.5f, 50}, {33, 56}, {27, 59}, {0, 60}}, 48);
  B.add("Oil filler and breather", "", chrome, cap.on(T(292, 422, 12))).shell = true;
  Soup rb = lathe({{0, 0}, {14, 0}, {14, 10}, {20, 12}, {20, 26}, {16, 30}, {0, 30}}, 32);
  B.add("Rear breather", "", black, rb.on(T(-296, 422, 12))).shell = true;
  B.add("Breather hose", "Feeds crankcase fumes back to the Webers.", rubber,
        tube(smooth({{-296, 446, 8}, {-300, 470, -14}, {-262, 474, -70}, {-190, 440, -128}, {-160, 392, -168}}, 12), 7.5f, 14)).shell = true;

  }
  // timing cover, water pump, thermostat
  Poly tc = {{-78, -48}, {92, -48}, {98, 20}, {132, 72}, {142, 112}, {130, 152}, {96, 172}, {50, 162}, {-24, 112}, {-72, 56}};
  tc = roundCorners(tc, 26, 6);
  Soup t = extrude(tc, 40, 9, 3).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {388, 0, 0}));
  Soup tin = extrude(inset(tc, 5), 34, 5, 2).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {383, 0, 0}));
  t.orient(); tin.orient(); tin.flip();
  Part& tp = B.add("Timing cover", k245 ? "Hides the chain that turns the camshaft at half crank speed. Bolts: 96 lb-in." : "Hides the chain that turns the camshaft at half crank speed.", red, t);
  tp.shell = true; tp.hasSolid = true;
  { Soup whole = t; whole.add(tin); tp.solid = bake(whole); }
  Part& ti = B.add("Timing cover", "", bareIron, tin); ti.shell = ti.noCap = true;
  Soup tb;
  for (Vec2 v : inset(roundCorners({{-78, -48}, {92, -48}, {98, 20}, {142, 112}, {96, 172}, {-24, 112}, {-72, 56}}, 4, 1), 9)) tb.add(bolt(11, 7), aim({387, v.y, v.x}, {1, 0, 0}));
  B.add("Timing cover bolts", "", zinc, tb).shell = true;

  Soup wp;
  wp.add(extrude(roundCorners({{-62, 138}, {40, 138}, {52, 178}, {52, 236}, {-62, 236}}, 18, 5), 34, 6).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {382, 0, 0})).orient());
  wp.add(cyl(46, 26, 6).on(aim({376, 192, 0}, {1, 0, 0})));
  wp.add(lathe({{0, 0}, {24, 0}, {20, 18}, {17, 24}, {0, 24}}, 32).on(aim({400, 192, 0}, {1, 0, 0})));
  wp.add(tubeR(smooth({{372, 178, -40}, {384, 168, -84}, {400, 160, -128}}, 8), [](float) { return 21.f; }, 24));
  B.add("Water pump", k245 ? "Bolts to its housing at 30 lb-ft for the 3/8 in ones and 205 lb-in for the 5/16 in ones." : "", alloy, wp);

  Soup th;
  th.add(box({362, 300, -20}, {36, 62, 74}, 9));
  th.add(tubeR(smooth({{368, 312, -20}, {378, 346, -20}, {400, 370, -20}, {432, 376, -20}}, 8), [](float t) { return t > 0.9f ? 23.f : 20.f; }, 26));
  B.add("Thermostat housing", "", alloy, th);
  B.add("Top radiator hose", "", rubber, tubeR(smooth({{410, 375, -20}, {452, 378, -20}, {492, 366, -24}, {528, 340, -30}}, 10), [](float) { return 25.f; }, 26, false));

  // sump
  Poly side = roundCorners({{344, -52}, {344, -106}, {80, -112}, {44, -202}, {-212, -210}, {-252, -118}, {-344, -104}, {-344, -52}}, 16, 5);
  auto z = [](const Soup& e, float z0) { return e.on(T(0, 0, z0)); };
  Soup so, whole = z(extrude(side, 200, 14, 3), -100);
  Poly inS = roundCorners({{341, -52}, {341, -103}, {78, -109}, {41, -199}, {-210, -207}, {-249, -115}, {-341, -101}, {-341, -52}}, 15, 5);
  Soup inner = z(extrude(inS, 194, 12, 3), -97).orient().flip();
  auto noTop = [](const Soup& q) {
    Soup r;
    for (size_t i = 0; i < q.p.size(); i += 3)
      if (!(q.p[i].y > -52.6f && q.p[i + 1].y > -52.6f && q.p[i + 2].y > -52.6f)) r.tri(q.p[i], q.p[i + 1], q.p[i + 2]);
    return r;
  };
  so.add(noTop(whole));
  Soup solidS = whole; solidS.add(inner);
  Soup rail;
  rail.add(box({0, -54, 109}, {692, 7, 22}, 2)); rail.add(box({0, -54, -109}, {692, 7, 22}, 2));
  so.add(rail); solidS.add(rail);
  Part& sp = B.add("Sump", k245 ? "Drain plug: 240 lb-in, which is 20 lb-ft. The 5/16 in pan bolts take 230 lb-in and the 1/4 in ones 95." : "Deep towards the back so the oil pickup stays covered under hard acceleration.", red, so);
  sp.shell = true; sp.solid = bake(solidS); sp.hasSolid = true;
  Part& si = B.add("Sump", "", bareIron, noTop(inner)); si.shell = si.noCap = true;
  Soup sb;
  for (int i = 0; i < 9; i++) for (float zz : {-111.f, 111.f}) sb.add(bolt(10, 6), aim({320 - i * 80.f, -57, zz}, {0, -1, 0}));
  B.add("Sump bolts", "", zinc, sb).shell = true;
  Material oil{{0.30f, 0.13f, 0.02f}, 0, 0.05f, Liquid, {0.42f, 0.20f, 0.03f}};
  Poly oilP = {{54, -150}, {40, -198}, {-209, -206}, {-238, -150}};
  B.add("Engine oil", "", oil, z(extrude(oilP, 188, 0), -94)).shell = true;
  Soup pick;
  pick.add(tube(smooth({{40, 30, 62}, {24, -60, 50}, {-40, -130, 20}, {-90, -176, 0}}, 8), 8, 14));
  pick.add(lathe({{0, 0}, {30, 0}, {34, 5}, {30, 12}, {8, 18}, {0, 18}}, 32).on(T(-90, -192, 0)));
  B.add("Oil pickup", "", zinc, pick);
}

void bottomEnd(Builder& B) {
  Soup webs, js;
  auto along = [](const Soup& s, float x, float ang) { return s.on(RX(ang) * basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {x, 0, 0})); };
  Poly w;
  for (int k = 0; k <= 14; k++) { float a = kPiF * k / 14; w.push_back({31 * std::cos(a), kThrow + 31 * std::sin(a)}); }
  w.push_back({-40, 6});
  w.push_back({-70, -22});
  for (int k = 0; k <= 12; k++) { float a = kPiF * (1.10f + 0.80f * k / 12); w.push_back({78 * std::cos(a), 78 * std::sin(a)}); }
  w.push_back({70, -22});
  w.push_back({40, 6});
  for (int c = 0; c < 6; c++) {
    float x = cylX(c), a = (float)sim::kFireAt[c] * D2R;
    webs.add(along(extrude(w, 17, 2.2f), x + 34, a));
    webs.add(along(extrude(w, 17, 2.2f), x - 17, a));
    js.add(cyl(27, 36, 0.5f, 40).on(RX(a) * aim({x - 18, kThrow, 0}, {1, 0, 0})));
  }
  js.add(cyl(32, 740, 1, 44).on(aim({-352, 0, 0}, {1, 0, 0})));
  js.add(cyl(18, 100, 1, 32).on(aim({352, 0, 0}, {1, 0, 0})));
  Part& cw = B.add("Crankshaft", k245 ? "Nodular iron on seven main bearings, with the same 3.68 in stroke and journal sizes as the 265." : "Six throws 120 degrees apart. Pistons rise in pairs, which is why a straight six is so smooth.", forged, webs);
  cw.move = Move::Crank; cw.inside = true;
  Part& cj = B.add("Crankshaft journals", "", journal, js);
  cj.move = Move::Crank; cj.inside = true;

  // pistons, rings, pins and rods
  Soup ps = lathe({{0, 37.4f}, {34, 37.6f}, {37, kPinToCrown}, {48.2f, kPinToCrown}, {48.9f, 39.6f}, {48.9f, 34}, {45.6f, 34}, {45.6f, 31.6f}, {48.9f, 31.6f},
                   {48.9f, 26.6f}, {45.6f, 26.6f}, {45.6f, 24.2f}, {48.9f, 24.2f}, {48.9f, 19}, {45.6f, 19}, {45.6f, 14.6f}, {48.9f, 14.6f}, {49.2f, 8}, {49.2f, -28},
                   {47, -29}, {44, -29}, {44, 14}, {40, 28}, {0, 30}}, 64);
  if (k245) {
    // flat crown, standing taller over a shorter rod
    const float h = kRise;
    ps = lathe({{0, kPinToCrown}, {47.6f, kPinToCrown}, {48.9f, 39.6f + h}, {48.9f, 34 + h}, {45.6f, 34 + h}, {45.6f, 31.6f + h}, {48.9f, 31.6f + h},
                {48.9f, 26.6f + h}, {45.6f, 26.6f + h}, {45.6f, 24.2f + h}, {48.9f, 24.2f + h}, {48.9f, 19 + h}, {45.6f, 19 + h}, {45.6f, 14.6f + h}, {48.9f, 14.6f + h},
                {49.2f, 8 + h}, {49.2f, -28 + h}, {47, -29 + h}, {44, -29 + h}, {44, 14 + h}, {40, 28 + h}, {0, 30 + h}}, 64).on(S(kBoreK, 1, kBoreK));
  }
  std::reverse(ps.p.begin(), ps.p.end());
  ps.orient();
  // trim the skirt on the pin sides
  Soup slim;
  for (size_t i = 0; i < ps.p.size(); i += 3) {
    Vec3 m = (ps.p[i] + ps.p[i + 1] + ps.p[i + 2]) * (1 / 3.f);
    if (m.y < 10 + kRise && std::fabs(m.x) > 34) continue;
    slim.tri(ps.p[i], ps.p[i + 1], ps.p[i + 2]);
  }
  slim.add(ringCyl(20, 12.2f, 26, 1).on(aim({14, 0, 0}, {1, 0, 0}))); slim.add(ringCyl(20, 12.2f, 26, 1).on(aim({-40, 0, 0}, {1, 0, 0})));
  slim.add(box({27, 16 + kRise / 2, 0}, {18, 24 + kRise, 30}, 3)); slim.add(box({-27, 16 + kRise / 2, 0}, {18, 24 + kRise, 30}, 3));
  Soup rings;
  for (float y : {31.7f, 24.3f}) rings.add(ringCyl(49.5f, 45.5f, 2.2f, 0.2f, 64).on(T(0, y, 0)));
  rings.add(ringCyl(49.4f, 45.5f, 1.2f, 0.2f, 64).on(T(0, 14.8f, 0))); rings.add(ringCyl(49.4f, 45.5f, 1.2f, 0.2f, 64).on(T(0, 17.6f, 0)));
  if (k245) rings = rings.on(T(0, kRise, 0) * S(kBoreK, 1, kBoreK));
  Soup pin = ringCyl(12, 7, 78, 1).on(aim({-39, 0, 0}, {1, 0, 0}));

  Poly beam;
  auto arc = [&](Vec2 c, float r, float a0, float a1, int n) { for (int k = 0; k <= n; k++) { float a = (a0 + (a1 - a0) * k / n) * D2R; beam.push_back({c.x + r * std::cos(a), c.y + r * std::sin(a)}); } };
  arc({0, 0}, 20, -50, 230, 18);
  const float up = 157 - kRodL;
  beam.push_back({-11.5f, -28}); beam.push_back({-15, -100 + up}); beam.push_back({-24, -122 + up});
  arc({0, -kRodL}, 36, 118, 422, 26);
  beam.push_back({24, -122 + up}); beam.push_back({15, -100 + up}); beam.push_back({11.5f, -28});
  Soup rod = extrude(beam, 13, 1.6f).on(T(0, 0, -6.5f));
  Soup flange;
  for (float sgn : {-1.f, 1.f}) {
    Poly edge = {{sgn * 11.5f, -22}, {sgn * 15, -100 + up}, {sgn * 21, -118 + up}, {sgn * 14, -120 + up}, {sgn * 8.5f, -100 + up}, {sgn * 6.5f, -22}};
    flange.add(extrude(edge, 24, 1.5f).on(T(0, 0, -12)));
  }
  rod.add(flange);
  rod.add(ringCyl(36, 27.4f, 27, 1.2f, 48).on(aim({0, -kRodL, -13.5f}, {0, 0, 1})));
  rod.add(ringCyl(20, 12.2f, 28, 1.2f, 40).on(aim({0, 0, -14}, {0, 0, 1})));
  for (float sgn : {-1.f, 1.f}) {
    rod.add(box({sgn * 37, -kRodL + 1, 0}, {15, 40, 20}, 3));
    rod.add(bolt(12, 9).on(aim({sgn * 38, -kRodL - 18, 0}, {0, -1, 0})));
  }
  rod = rod.on(RY(kPiF / 2));
  for (int c = 0; c < 6; c++) {
    Part& a = B.add("Piston", k245 ? "3.760 in, flat on top. A 265 piston is 3.910 in, so the two don't swap. Late low-compression engines have a dished top instead." : "Travels 3.68 inches down and back every turn: about 17 metres a second at 5,600 rpm.", pistonM, slim, 30);
    a.move = Move::Piston; a.idx = c; a.inside = true;
    Part& r = B.add("Piston rings", "", journal, rings); r.move = Move::Piston; r.idx = c; r.inside = true;
    Part& q = B.add("Gudgeon pin", "", journal, pin); q.move = Move::Piston; q.idx = c; q.inside = true;
    Part& d = B.add("Connecting rod", k245 ? "5.75 in between centres. Nuts: 45 lb-ft, threads oiled." : "", forged, rod); d.move = Move::Rod; d.idx = c; d.inside = true;
  }

  // flywheel, clutch, balancer, pulleys
  Soup fw;
  fw.add(lathe({{0, 0}, {150, 0}, {158, 3}, {158, 24}, {150, 27}, {0, 27}}, 96).on(aim({-352, 0, 0}, {-1, 0, 0})));
  Part& f = B.add("Flywheel", k245 ? "Bolts to the crank at 55 lb-ft." : "", steel, fw); f.move = Move::Crank; f.inside = true;
  Part& rg = B.add("Starter ring gear", "The starter motor's pinion throws into these teeth.", forged, gear(132, 158, 164, 13).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {-362, 0, 0})), 20);
  rg.move = Move::Crank; rg.inside = true;
  Soup cl = lathe({{40, 34}, {62, 38}, {96, 34}, {118, 24}, {134, 20}, {136, 0}}, 72).on(aim({-379, 0, 0}, {-1, 0, 0}));
  for (int k = 0; k < 18; k++) cl.add(box({0, 58, 0}, {2, 34, 7}, 0.6f).on(RX(k * 20 * D2R) * T(-417, 0, 0)));
  for (int k = 0; k < 6; k++) cl.add(bolt(13).on(RX(k * 60 * D2R) * aim({-396, 126, 0}, {-1, 0, 0})));
  Part& cp = B.add("Clutch", "", zinc, cl); cp.move = Move::Crank; cp.inside = true;

  Soup hb;
  hb.add(lathe({{0, 0}, {34, 0}, {34, 8}, {62, 10}, {62, 3}, {88, 3}, {90, 5}, {90, 25}, {88, 27}, {66, 27}, {64, 20}, {40, 20}, {38, 30}, {0, 30}}, 80).on(aim({391, 0, 0}, {1, 0, 0})));
  hb.add(lathe({{0, 0}, {76, 0}, {78, 2}, {70, 10}, {78, 18}, {76, 20}, {58, 20}, {50, 14}, {0, 14}}, 80).on(aim({420, 0, 0}, {1, 0, 0})));
  Part& h = B.add("Harmonic balancer", k245 ? "Soaks up the twist of the long crank. The pulley bolts to it at 30 lb-ft." : "Soaks up the twist of a long six-cylinder crank before it breaks something.", alloyFine, hb); h.move = Move::Crank; h.inside = true;
  Part& hbB = B.add("Balancer bolt", "", steel, bolt(26, 14).on(aim({434, 0, 0}, {1, 0, 0}))); hbB.move = Move::Crank; hbB.inside = true;
}

void valvetrain(Builder& B) {
  using sim::valveLift;
  Soup cam = cyl(13, 700, 1, 28).on(aim({-342, 0, 0}, {1, 0, 0}));
  Soup lobes;
  for (int k = 0; k < 7; k++) cam.add(cyl(24, 20, 1, 40).on(aim({(3 - k) * kPitch - 10, 0, 0}, {1, 0, 0})));
  for (int c = 0; c < 6; c++)
    for (bool ex : {false, true}) {
      Poly l;
      double peak = ex ? sim::kExPeak : sim::kInPeak;
      for (int k = 0; k < 90; k++) {
        double a = 2 * kPiF * k / 90, crank = a * 2 / D2R;
        if (crank > 360) crank -= 720;
        float r = 17 + (float)valveLift(peak + crank, !ex) * 1000 / kRatio;
        l.push_back({r * (float)std::sin(a), r * (float)std::cos(a)});
      }
      float x = valveGeo(c, ex).seat.x, at = (float)((sim::kFireAt[c] + peak) / 2) * D2R;
      lobes.add(extrude(l, 17, 0.6f).on(RX(at) * basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {x + 8.5f, 0, 0})));
    }
  cam.add(lobes);
  Part& p = B.add("Camshaft", k245 ? "The standard grind: 256 degrees intake, 252 exhaust, only 39 of overlap. That's why it idles so much smoother than an E49." : "E49-style grind: valves open for about 312 and 319 degrees. That long overlap is what makes the idle lumpy.", journal, cam, 24);
  p.move = Move::Cam; p.inside = true;

  Soup cs = gear(36, 45, 50.5f, 9).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {365, 0, 0}));
  cs.add(cyl(26, 14, 2).on(aim({358, 0, 0}, {1, 0, 0})));
  for (int k = 0; k < 3; k++) cs.add(bolt(14).on(RX(k * 120 * D2R) * aim({371, 15, 0}, {1, 0, 0})));
  Part& g = B.add("Cam sprocket", k245 ? "Twice the teeth of the crank sprocket, so the cam turns at half speed. Screws: 30 lb-ft." : "Twice the teeth of the crank sprocket, so the cam turns at half speed.", steel, cs, 20); g.move = Move::Cam; g.inside = true;
  Part& kg = B.add("Crank sprocket", "", steel, gear(18, 21.5f, 27, 9).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {365, 0, 0})), 20); kg.move = Move::Crank; kg.inside = true;

  B.m.chain = beltPath({{{0, 0}, 25.2f}, {{kCamZ, kCamY}, 48.6f}}, 40);
  B.m.chainLen = B.m.chain.back().s + len(B.m.chain.front().p - B.m.chain.back().p);
  float pitch = B.m.chainLen / kChainLinks;
  Soup link;
  Poly lp = roundCorners({{-pitch * 0.62f, -3.6f}, {pitch * 0.62f, -3.6f}, {pitch * 0.62f, 3.6f}, {-pitch * 0.62f, 3.6f}}, 3.5f, 4);
  link.add(extrude(lp, 1.8f).on(T(0, 0, 5))); link.add(extrude(lp, 1.8f).on(T(0, 0, -6.8f)));
  link.add(cyl(3, 14, 0.3f, 12).on(aim({-pitch / 2, 0, -7}, {0, 0, 1})));
  for (int i = 0; i < kChainLinks; i++) {
    Part& q = B.add("Timing chain", "", i % 2 ? steel : forged, link); q.move = Move::Chain; q.idx = i; q.inside = true;
  }

  for (int c = 0; c < 6; c++)
    for (bool ex : {false, true}) {
      ValveGeo v = valveGeo(c, ex);
      int id = c * 2 + ex;
      Poly prof = {{0, -1.5f}, {v.r - 2, -1.5f}, {v.r, 0}, {v.r, 1.4f}, {v.r - 2.4f, 4}, {v.r * 0.55f, 8.5f}, {v.r * 0.28f, 15}, {4.6f, 26}, {4.6f, 118}, {3.8f, 119}, {0, 119}};
      Material vm = ex ? steel : journal;
      if (ex) vm.color = {0.50f, 0.43f, 0.37f};
      Part& a = B.add(ex ? "Exhaust valve" : "Intake valve", k245 ? (ex ? "1.50 in head, against 1.60 in on a 265. Opens .420 in." : "1.84 in head, against 1.96 in on a 265. Opens .420 in.") : ex ? "1.60 in head. Lets the burnt gas out into the extractors." : "1.96 in head, big for the time. Leans 9 degrees one way while its partner leans 9 the other.", vm, lathe(prof, 40).on(aim(v.seat, v.axis)));
      a.move = Move::Valve; a.idx = id; a.inside = true;
      Part& s = B.add("Valve spring", "", steel, spring(14.5f, 2.1f, 38, 5.2f).on(T(0, 72, 0)));
      s.move = Move::Spring; s.idx = id; s.inside = true;
      Part& r = B.add("Spring retainer", "", zinc, lathe({{4.6f, 0}, {10, -2}, {11, 0}, {17.5f, 0.5f}, {17.5f, 3}, {9, 5}, {7, 7}, {4.6f, 7}}, 32).on(aim(v.seat, v.axis) * T(0, 110, 0)));
      r.move = Move::Retainer; r.idx = id; r.inside = true;

      Soup rk;
      Poly rp = roundCorners({{-46, 2}, {-42, -5}, {-26, -6}, {-12, -9}, {10, -9}, {24, -4}, {34, -2}, {34, 5}, {22, 7}, {12, 11}, {-12, 11}, {-28, 8}, {-44, 7}}, 3, 3);
      rk.add(extrude(rp, 15, 2).on(T(0, 0, -7.5f)));
      rk.add(cyl(11, 20, 2, 28).on(aim({0, 1, -10}, {0, 0, 1})));
      rk = rk.on(RY(-kPiF / 2));               // long arm (-x) ends up over the valve at -z
      Part& k = B.add("Rocker arm", k245 ? "Turns .246 in of lift at the lifter into .420 in at the valve. Held by a 45 lb-ft screw." : "Each one pivots on its own stud. Multiplies the cam's lift by roughly one and a half.", alloyFine, rk);
      k.move = Move::Rocker; k.idx = id; k.inside = true;
      Soup st;
      st.add(cyl(5, 74, 0.8f, 16)); st.add(bolt(15, 11).on(T(0, 60, 0)));
      B.add("Rocker stud", "", zinc, st.on(aim(v.seat, v.axis) * T(0, 72, 41))).inside = true;

      Vec3 top = v.seat + v.axis * 119 + Vec3{0, 0, 67};
      Vec3 bot{v.seat.x, 174, kCamZ - 2};
      Vec3 d = top - bot;
      Part& u = B.add("Pushrod", "", steel, cyl(4, len(d), 1.5f, 14).on(aim(bot, d)));
      u.move = Move::Pushrod; u.idx = id; u.inside = true;
      Part& l = B.add("Hydraulic lifter", k245 ? "Fills with oil to take up the slack, so there are no valve clearances to set." : "", journal, lathe({{0, 0}, {11.2f, 0}, {11.6f, 0.6f}, {11.6f, 14}, {10.6f, 15}, {10.6f, 20}, {11.6f, 21}, {11.6f, 40}, {8, 40}, {6, 36}, {0, 35}}, 28).on(T(v.seat.x, kCamY + 17, kCamZ)));
      l.move = Move::Lifter; l.idx = id; l.inside = true;
    }
}

// The pipe, muffler and tailpipe behind either engine.
void muffler(Builder& B, float pipeR) {
  Soup ex;
  ex.add(tubeR(smooth({{-496, -106, -194}, {-540, -112, -196}, {-600, -118, -180}, {-660, -120, -150}, {-700, -120, -140}}, 9), [=](float t) { return k245 ? pipeR + 3 : t < 0.2f ? 36.f - 25 * t : pipeR; }, 28));
  Part& pp = B.add("Exhaust pipe", "", extractor, ex); pp.muffler = true;
  Soup mf;
  Poly ov = roundCorners({{-100, -58}, {100, -58}, {100, 58}, {-100, 58}}, 52, 12);
  mf.add(extrude(ov, 370, 12, 4).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {-690, -120, -140})));
  for (float x : {-712.f, -1036.f}) mf.add(extrude(inset(ov, -2), 8, 2.5f).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {x, -120, -140})));
  Material alz = zinc; alz.color = {0.55f, 0.55f, 0.56f}; alz.rough = 0.45f;
  Part& mp = B.add("Muffler", "Switch to open pipes to take this off.", alz, mf); mp.muffler = true;
  Soup tl = tubeR(smooth({{-1054, -120, -140}, {-1120, -118, -140}, {-1190, -124, -140}, {-1250, -138, -140}}, 9), [](float) { return 27.f; }, 28, false);
  Soup ti = tubeR(smooth({{-1054, -120, -140}, {-1120, -118, -140}, {-1190, -124, -140}, {-1250, -138, -140}}, 9), [](float) { return 25.f; }, 28, false);
  tl.add(ti.flip());
  Part& tp = B.add("Tailpipe", "", alz, tl); tp.muffler = true;
  Soup hang;
  for (float x : {-740.f, -1010.f}) {
    hang.add(box({x, -370, -140}, {26, 350, 26}, 3));
    hang.add(box({x, -190, -140}, {30, 14, 190}, 4));
    hang.add(box({x, kFloorY + 6, -140}, {60, 12, 260}, 3));
  }
  Part& hp = B.add("Exhaust stand", "", black, hang); hp.muffler = true; hp.stand = true;
}

void webersAndExtractors(Builder& B) {
  // one cast manifold carrying three twin-choke 45 DCOEs
  const float cz = -186, cy = 312, tilt = 5 * D2R;
  const float cx[3] = {224, 0, -224};
  Soup man, runBolts;
  for (int k = 0; k < 3; k++) {
    Mat4 at = T(cx[k], cy, cz) * RX(tilt) * RY(kPiF);
    man.add(extrude(rrect(150, 66, 20), 11, 2).on(at * T(0, 0, -11)));
    for (int s = 0; s < 2; s++) {
      int c = k * 2 + s;
      float x = portX(c, false), bx = cx[k] + (s == 0 ? 45.f : -45.f);
      man.add(tubeR(smooth({{x, 302, -88}, {x, 303, -108}, {(x + bx) / 2, 306, -142}, {bx, 311, -170}, {bx, 312, -182}}, 8), [](float t) { return 27.5f + 1.5f * std::sin(t * 3.1f); }, 28));
    }
    man.add(box({cx[k], 306, -140}, {58, 20, 60}, 7));
  }
  for (int c = 0; c < 6; c++) {
    float x = portX(c, false);
    man.add(extrude(rrect(60, 58, 14), 10, 2).on(T(x, 302, -90) * RY(kPiF)));
  }
  man.add(tube({{262, 330, -128}, {-262, 330, -128}}, 10, 18));       // balance tube
  B.add("Six Pack manifold", "Cast alloy with a short, nearly straight run to every cylinder.", alloy, man);
  for (int c = 0; c < 6; c++) {
    float xi = portX(c, false), xe = portX(c, true), mid = (xi + xe) / 2;
    for (float y : {282.f, 324.f}) runBolts.add(bolt(12, 9), aim({mid, y, -98}, {0, 0, -1}));
  }
  B.add("Manifold bolts", "", zinc, runBolts);

  const char* wn = "Weber 45 DCOE";
  const char* wt = "Side-draught, two barrels each, one barrel per cylinder. Three of them make it a Six Pack.";
  Soup bodies, brassy, trim, fbase, fmesh, levers;
  for (int k = 0; k < 3; k++) {
    Mat4 at = T(cx[k], cy, cz) * RX(tilt) * RY(kPiF);
    Soup b;
    b.add(extrude(rrect(148, 62, 18), 8, 1.2f));
    for (float x : {-45.f, 45.f}) {
      b.add(cyl(32, 40, 1.5f, 40).on(aim({x, 0, 6}, {0, 0, 1})));
      b.add(ringCyl(35, 26, 26, 2, 44).on(aim({x, 0, 100}, {0, 0, 1})));
      b.add(cyl(9, 22, 1.5f, 20).on(aim({x, 26, 22}, {0, 1, 0.12f})));
      b.add(box({x, 34, 34}, {24, 12, 22}, 3));
    }
    b.add(box({0, 4, 72}, {156, 74, 62}, 9));
    b.add(box({0, -30, 70}, {84, 26, 54}, 8));                    // float bowl belly
    b.add(box({0, 45, 70}, {112, 14, 66}, 4));                    // lid
    b.add(box({0, 53, 60}, {70, 8, 44}, 3));
    b.add(cyl(26, 12, 3, 44).on(T(0, 55, 80)));                   // jet inspection cover
    b.add(box({62, 44, 52}, {26, 18, 30}, 5));
    b.add(cyl(9, 26, 1.5f, 20).on(aim({50, 56, 48}, {1, 0.1f, 0})));
    for (int q = -3; q <= 3; q++) b.add(box({q * 20.f, 4, 104}, {3, 62, 6}, 1.2f));
    bodies.add(b, at);
    Soup g;
    g.add(bolt(13, 9).on(aim({76, 58.6f, 48}, {1, 0.1f, 0})));
    g.add(ringCyl(8, 3, 9, 1, 20).on(aim({66, 57.6f, 48}, {1, 0.1f, 0})));
    for (float x : {-45.f, 45.f}) {
      g.add(cyl(4.4f, 17, 1, 14).on(aim({x, 47, 24}, {0, 1, 0.12f})));
      g.add(spring(5.4f, 0.8f, 11, 5).on(aim({x, 46, 24}, {0, 1, 0.12f})));
      g.add(cyl(6, 5, 1, 6).on(aim({x + 13, 41, 34}, {0, 1, 0})));
    }
    g.add(cyl(4, 20, 1, 12).on(T(0, 64, 80)));
    g.add(box({0, 80, 80}, {26, 9, 3}, 1.3f));                    // wing nut
    brassy.add(g, at);
    Soup t;
    for (float x : {-50.f, 50.f}) for (float z : {42.f, 98.f}) t.add(cyl(4, 5, 1, 14).on(T(x, 51, z)));
    for (float x : {-70.f, 0.f, 70.f}) for (float y : {-24.f, 24.f}) t.add(bolt(11, 9).on(aim({x, x == 0 ? y * 1.05f : y, 8}, {0, 0, 1})));
    t.add(cyl(4.6f, 196, 0.6f, 16).on(aim({-98, 0, 26}, {1, 0, 0})));
    trim.add(t, at);

    Poly oval = roundCorners({{-104, -56}, {104, -56}, {104, 56}, {-104, 56}}, 50, 14);
    fbase.add(extrude(oval, 4, 1.4f).on(at * T(0, 2, 124)));
    fbase.add(extrude(inset(oval, -1.5f), 8, 3, 3).on(at * T(0, 2, 180)));
    { std::vector<Path> rg; float in[6] = {6, 9, 13, 17, 22, 60}, up[6] = {188, 191.5f, 192, 189, 187.6f, 187.2f};
      for (int q = 0; q < 6; q++) { Path pr; for (Vec2 v2 : inset(oval, std::min(in[q], 52.f))) pr.push_back({v2.x, v2.y, up[q]}); rg.push_back(pr); }
      Soup lid = loft(rg, false, true); fbase.add(lid.on(at * T(0, 2, 0))); }
    for (float x : {-45.f, 45.f}) fbase.add(bolt(12, 9).on(at * aim({x, 2, 189}, {0, 0, 1})));
    fmesh.add(extrude(inset(oval, 4), 54, 0).on(at * T(0, 2, 127)));
  }
  B.add(wn, wt, alloyFine, bodies);
  B.add(wn, wt, brass, brassy);
  B.add(wn, wt, zinc, trim);
  B.add("Air filters", "One gauze filter for each Weber. Most of the roar you hear up front comes through these.", polished, fbase);
  Material gz{{0.50f, 0.36f, 0.19f}, 1, 0.42f, MeshFilter, {0.5f, 0.4f, 0.2f}};
  B.add("Air filters", "One gauze filter for each Weber. Most of the roar you hear up front comes through these.", gz, fmesh);

  // fuel rail and hoses
  Soup rail, hoses;
  rail.add(tube({{300, 402, -222}, {-250, 402, -222}}, 6, 16));
  for (int k = 0; k < 3; k++) hoses.add(tube(smooth({{cx[k] - 72, 402, -224}, {cx[k] - 86, 398, -228}, {cx[k] - 90, 382, -233}, {cx[k] - 80, 372, -236}}, 8), 5.5f, 12));
  hoses.add(tube(smooth({{298, 402, -222}, {344, 400, -214}, {392, 360, -150}, {402, 250, -82}, {404, 110, -110}, {372, -20, -112}, {330, -70, -40}, {330, -66, 70}, {262, -10, 142}, {214, 18, 148}}, 12), 5, 12));
  B.add("Fuel rail", "", zinc, rail);
  B.add("Fuel hose", "", rubber, hoses);

  // throttle shaft levers and the rod that links them
  Soup lk;
  lk.add(tube({{300, 372, -150}, {-300, 372, -150}}, 5, 14));
  for (float x : {250.f, 112.f, -112.f, -250.f}) lk.add(box({x, 356, -148}, {8, 40, 16}, 3));
  B.add("Throttle linkage", "Opens all three Webers together. Keeping them in step was half the job of owning one.", zinc, lk);
  for (int k = 0; k < 3; k++) {
    Soup lv;
    Poly lp = roundCorners({{-9, -9}, {9, -9}, {7, 46}, {-7, 46}}, 6, 4);
    lv.add(extrude(lp, 4, 0.8f).on(T(0, 0, -2) )); lv.add(cyl(4, 12, 1, 12).on(aim({0, 40, -2}, {0, 0, 1})));
    Part& q = B.add("Throttle lever", "Watch these when you press the pedal.", brass, lv.on(RY(kPiF / 2)));
    q.move = Move::Throttle; q.idx = k;
  }

  // extractors: three into one, twice
  Soup prim, flanges;
  const Vec3 endF{-96, -52, -176}, endR{-330, -14, -214};
  auto run = [&](std::vector<Vec3> pts) { prim.add(tube(smooth(pts, 10), 21, 22)); };
  for (int c = 0; c < 6; c++) {
    float x = portX(c, true);
    flanges.add(extrude(rrect(50, 60, 12), 9, 1.5f).on(T(x, 300, -90) * RY(kPiF)));
  }
  auto X = [&](int c) { return portX(c, true); };
  run({{X(0), 300, -88}, {X(0), 296, -122}, {X(0) - 6, 252, -150}, {X(0) - 26, 160, -160}, {X(0) - 86, 58, -168}, {150, -14, -178}, {20, -40, -184}, {-96, -40, -190}});
  run({{X(1), 300, -88}, {X(1), 294, -118}, {X(1) - 6, 246, -140}, {X(1) - 20, 150, -142}, {90, 50, -146}, {24, -16, -152}, {-40, -38, -158}, {-96, -40, -161}});
  run({{X(2), 300, -88}, {X(2), 296, -124}, {X(2) - 4, 252, -156}, {X(2) - 14, 160, -176}, {40, 50, -186}, {-6, -40, -186}, {-50, -64, -178}, {-96, -66, -175}});
  run({{X(3), 300, -88}, {X(3), 296, -124}, {X(3) - 6, 256, -156}, {X(3) - 26, 184, -184}, {-152, 100, -204}, {-214, 34, -218}, {-276, 4, -226}, {-330, -1, -228}});
  run({{X(4), 300, -88}, {X(4), 292, -116}, {X(4) - 6, 246, -138}, {X(4) - 22, 168, -152}, {-206, 88, -172}, {-250, 30, -190}, {-296, 4, -198}, {-330, -1, -199}});
  run({{X(5), 300, -88}, {X(5) - 2, 294, -120}, {X(5) - 4, 250, -146}, {X(5) + 2, 170, -166}, {X(5) + 8, 90, -186}, {-302, 14, -204}, {-314, -20, -212}, {-330, -27, -213}});
  Part& e = B.add("Extractors", "Tuned-length pipes, three into one twice. Their length is what puts the torque peak near 4,400 rpm.", extractor, prim); e.hot = true;
  Part& ef = B.add("Extractor flanges", "", steel, flanges); (void)ef;
  Soup col;
  auto merge = [](Vec3 a, std::vector<Vec3> rest) {
    std::vector<Vec3> p = {a};
    p.insert(p.end(), rest.begin(), rest.end());
    return tubeR(smooth(p, 9), [](float t) { return t < 0.22f ? 38 - 9.5f * (t / 0.22f) : 28.5f; }, 28);
  };
  col.add(merge(endF, {{-150, -56, -178}, {-230, -78, -186}, {-330, -96, -190}, {-420, -104, -190}, {-500, -106, -192}}));
  col.add(merge(endR, {{-380, -14, -216}, {-430, -30, -222}, {-466, -62, -222}, {-500, -92, -214}, {-516, -104, -205}}));
  B.add("Collectors", "Where each trio of pipes joins.", extractor, col).hot = true;
  muffler(B, 31);
}

// The standard engine's breathing: one two-barrel Carter under a round air cleaner,
// on a branched manifold bolted to a cast-iron exhaust manifold with a single outlet.
// Layout from the manual's photographs; the castings' exact shapes are estimated.
void carterAndIron(Builder& B) {
  const float cz = -168, pad = 352;
  Soup man, studs;
  man.add(box({0, 326, cz}, {150, 40, 92}, 12, 4));
  man.add(extrude(rrect(104, 84, 12), 12, 2).on(aim({0, pad - 12, cz}, {0, 1, 0}) * RX(-kPiF / 2)));
  man.add(box({0, 296, cz}, {96, 34, 74}, 8, 3));                       // hot spot, sits on the exhaust manifold
  for (int c = 0; c < 6; c++) {
    float x = portX(c, false), side = x > 0 ? 1.f : -1.f, far = std::fabs(x) / 262, bx = side * (24 + 34 * far);
    man.add(tubeR(smooth({{x, 302, -88}, {x, 304, -112}, {x - side * 10 * far, 312, -138 - 14 * far}, {lerp(x, bx, 0.42f), 322, cz - 10 * far}, {lerp(x, bx, 0.8f), 326, cz - 4}, {bx, 327, cz}}, 10),
                  [](float t) { return 24.5f - 1.5f * std::sin(t * 3.1f); }, 26));
    man.add(extrude(rrect(58, 56, 13), 10, 2).on(T(x, 302, -90) * RY(kPiF)));
  }
  Material castGrey = bareIron; castGrey.color = {0.62f, 0.62f, 0.61f}; castGrey.metal = 0.35f; castGrey.rough = 0.55f;
  B.add("Intake manifold", "One carburettor feeds all six through branched arms. Nuts to the head: 120 lb-in, which is only 10 lb-ft, and they strip easily.", castGrey, man);
  for (int c = 0; c < 6; c++) {
    float mid = (portX(c, false) + portX(c, true)) / 2;
    for (float y : {282.f, 324.f}) studs.add(bolt(12, 9), aim({mid, y, -98}, {0, 0, -1}));
  }
  B.add("Manifold nuts", "120 lb-in, or 10 lb-ft. The manual warns not to overtighten them.", zinc, studs);

  // exhaust manifold
  Material rusty = bareIron; rusty.color = {0.28f, 0.225f, 0.19f}; rusty.rough = 0.62f;
  Soup em;
  const float lx = -70, ly = 232, lz = -146;
  for (int c = 0; c < 6; c++) {
    float x = portX(c, true), s = x > lx ? -1.f : 1.f;
    em.add(tubeR(smooth({{x, 299, -88}, {x, 294, -112}, {x + s * 6, 270, -134}, {x + s * 20, 244, lz}, {x + s * 40, ly + 2, lz}}, 8), [](float) { return 21.5f; }, 22));
    em.add(extrude(rrect(50, 58, 11), 11, 1.5f).on(T(x, 299, -90) * RY(kPiF)));
  }
  float xf = portX(0, true) - 20, xr = portX(5, true) + 20;
  em.add(tubeR({{xf, ly + 4, lz}, {120, ly + 1, lz}, {20, ly - 1, lz}, {lx, ly - 4, lz}}, [](float t) { return 21 + 7 * t; }, 26));
  em.add(tubeR({{xr, ly + 4, lz}, {-180, ly, lz}, {lx, ly - 4, lz}}, [](float t) { return 21 + 7 * t; }, 26));
  em.add(box({-20, 258, -152}, {104, 52, 66}, 9, 3));                    // riser box under the carburettor
  em.add(tubeR(smooth({{lx, ly, lz}, {lx, 206, -150}, {lx - 2, 178, -160}}, 6), [](float t) { return 31 - 2 * t; }, 28));
  em.add(extrude(roundCorners({{-52, 0}, {0, -36}, {52, 0}, {0, 36}}, 14, 5), 12, 2).on(aim({lx - 2, 170, -163}, {-0.06f, 1, 0.36f}) * RX(-kPiF / 2)));
  B.add("Exhaust manifold", "Cast iron, all six into one outlet. The cylinders sit at different distances from it, which gives the standard engine its uneven burble.", rusty, em).hot = true;
  Soup hv;
  hv.add(cyl(4, 100, 0.6f, 14).on(aim({lx + 46, 200, -152}, {-1, 0, 0})));
  hv.add(extrude(roundCorners({{-9, -9}, {12, -9}, {20, 22}, {-6, 26}}, 7, 4), 7, 1.5f).on(aim({lx + 42, 200, -152}, {1, 0, 0}) * RX(-kPiF / 2)));
  B.add("Heat control valve", "Sends exhaust heat under the carburettor until the engine warms up. They often seize, so check it turns freely.", steel, hv);

  // carburettor
  Mat4 at = T(0, pad, cz);
  Soup body, brassy, trim;
  body.add(extrude(rrect(100, 78, 10), 9, 1.5f).on(at * RX(-kPiF / 2)));
  body.add(box({0, 22, 0}, {92, 26, 66}, 6, 3).on(at));
  body.add(box({0, 48, -4}, {104, 34, 74}, 7, 3).on(at));                // main body
  body.add(box({0, 50, 40}, {92, 36, 34}, 7, 3).on(at));                 // float bowl, towards the head
  body.add(box({0, 70, 6}, {112, 10, 98}, 4, 2).on(at));                 // air horn flange
  body.add(ringCyl(46, 41, 24, 1.5f, 52).on(at * T(0, 74, -8)));
  for (float x : {-34.f, 34.f}) body.add(cyl(9, 18, 2, 20).on(at * T(x, 74, 36)));
  body.add(cyl(10, 26, 2, 22).on(at * aim({44, 62, 44}, {1, 0, 0})));
  for (float x : {-44.f, 0.f, 44.f}) for (float z : {-34.f, 48.f}) trim.add(bolt(9, 5).on(at * T(x, 75, z)));
  trim.add(cyl(4.5f, 150, 0.6f, 16).on(at * aim({-75, 14, -2}, {1, 0, 0})));
  trim.add(cyl(3, 118, 0.5f, 12).on(at * aim({-59, 88, -8}, {1, 0, 0})));   // choke shaft
  trim.add(tube(smooth({{-58, 440 - pad, -8}, {-66, 60, -20}, {-62, 22, -22}}, 8), 2.2f, 10).on(at));
  for (float x : {-42.f, 42.f}) trim.add(bolt(13, 9).on(at * T(x, 9, -31)));
  brassy.add(cyl(8, 16, 1, 6).on(at * aim({66, 62, 44}, {1, 0, 0})));
  brassy.add(cyl(3.2f, 30, 0.8f, 12).on(at * T(-20, 78, 30))); brassy.add(cyl(5, 14, 1, 6).on(at * aim({22, 18, -40}, {0, 0.1f, -1}))); brassy.add(cyl(5, 14, 1, 6).on(at * aim({-22, 18, -40}, {0, 0.1f, -1})));
  const char* cn = "Carter two-barrel carburettor";
  const char* ct = "Two throats, 1-7/16 in at the throttles and 1-3/16 in at the venturis. The manual says 240 lb-in where it bolts to the manifold.";
  B.add(cn, ct, alloyFine, body); B.add(cn, ct, brass, brassy); B.add(cn, ct, zinc, trim);
  Soup lv;
  lv.add(extrude(roundCorners({{-10, -10}, {10, -10}, {8, 44}, {-8, 44}}, 7, 4), 4, 0.8f).on(T(0, 0, -2))); lv.add(cyl(4, 12, 1, 12).on(aim({0, 37, -2}, {0, 0, 1})));
  Part& q = B.add("Throttle lever", "Watch this when you press the pedal.", brass, lv.on(RY(kPiF / 2)));
  q.move = Move::Throttle; q.idx = 0;

  // round air cleaner, sitting over the rocker cover like the photographs
  const float ay = pad + 88, R = 158;
  const Vec3 ac{0, ay, cz + 6};
  const char* an = "Air cleaner"; const char* at2 = "One round paper element does the lot. The snorkel gives the soft moan you hear under load.";
  Soup pan = lathe({{40, 4}, {70, 0}, {R - 22, 0}, {R - 4, 7}, {R, 14}, {R, 66}, {R + 3, 68}, {R + 3, 71}, {R - 2, 72}, {R - 2, 66}, {40, 8}}, 120).on(T(ac));
  pan.add(loft([&] { std::vector<Path> r;
    for (int k = 0; k <= 8; k++) { float t = k / 8.f, w = 38 - 6 * t, h = 22 - 1.f * t; Path p; for (Vec2 v : roundCorners({{-w, -h}, {w, -h}, {w, h}, {-w, h}}, 13, 5)) p.push_back({R - 26 + 118 * t, 36 + v.y, 34 + v.x}); r.push_back(p); }
    return r; }(), true, true).on(T(ac)));
  Soup mouth = loft([&] { std::vector<Path> r; for (float x : {R + 88.f, R + 92.8f}) { Path p; for (Vec2 v : roundCorners({{-27, -16}, {27, -16}, {27, 16}, {-27, 16}}, 11, 5)) p.push_back({x, 36 + v.y, 34 + v.x}); r.push_back(p); } return r; }(), true, true).on(T(ac));
  Material satin{{0.020f, 0.020f, 0.021f}, 0, 0.30f, Plain, {0.05f, 0.05f, 0.05f}}, dark{{0.002f, 0.002f, 0.002f}, 0, 0.9f, Plain, {}};
  B.add(an, at2, satin, pan, 30); B.add(an, "", dark, mouth);
  Soup lid = lathe({{0, 82}, {30, 82}, {38, 78}, {92, 79}, {98, 84}, {R - 24, 84}, {R - 8, 80}, {R + 1, 74}, {R + 1, 71.5f}, {0, 71.5f}}, 120).on(T(ac));
  B.add(an, at2, satin, lid, 30);
  Soup wing = cyl(4, 16, 1, 14).on(T(ac + Vec3{0, 81, 0}));
  wing.add(cyl(9, 7, 1.5f, 20).on(T(ac + Vec3{0, 82, 0}))); wing.add(box(ac + Vec3{0, 92, 0}, {36, 11, 3.5f}, 1.5f));
  B.add("Wing nut", "", zinc, wing);
  // HEMI 245 round the passenger side, wrapped onto the curve
  int mw = 0; const int mh = 150; const float tall = 37;
  std::vector<uint8_t> mask = letterMask("HEMI 245", mh, mw);
  Soup text; const float mmPer = tall / mh, rr = R + 0.7f;
  auto on = [&](float u, float v) { float a = (u - mw * mmPer / 2) / rr; return ac + Vec3{-rr * std::sin(a), 21.5f + v, -rr * std::cos(a)}; };
  for (int y = 0; y < mh; y++)
    for (int x = 0; x < mw;) {
      if (mask[y * mw + x] < 128) { x++; continue; }
      int e = x; while (e < mw && mask[y * mw + e] >= 128 && e - x < 16) e++;
      float v1 = tall - y * mmPer, v0 = v1 - mmPer;
      Vec3 a = on(x * mmPer, v0), b = on(e * mmPer, v0), c = on(e * mmPer, v1), d = on(x * mmPer, v1);
      if (dot(cross(b - a, c - a), a - ac - Vec3{0, a.y - ac.y, 0}) < 0) text.quad(d, c, b, a); else text.quad(a, b, c, d);
      x = e;
    }
  Material cream{{0.86f, 0.83f, 0.74f}, 0, 0.35f, Plain, {}};
  B.add(an, at2, cream, text, 60);

  // fuel: pump, inline filter, over the rocker cover to the carburettor
  Soup hose, fl;
  hose.add(tube(smooth({{160, 34, 150}, {146, 60, 160}, {150, 130, 160}, {150, 178, 152}}, 10), 5, 12));
  hose.add(tube(smooth({{150, 236, 150}, {150, 300, 146}, {148, 380, 122}, {142, 428, 62}, {126, 431, 0}, {112, 424, -70}, {96, pad + 64.f, cz + 44}, {80, pad + 62.f, cz + 44}}, 12), 5, 12));
  fl.add(lathe({{0, 0}, {5, 0}, {6, 6}, {19, 10}, {20, 13}, {20, 45}, {19, 48}, {6, 52}, {5, 58}, {0, 58}}, 30).on(T(150, 178, 151)));
  B.add("Fuel hose", "", rubber, hose).shell = true;
  B.add("Fuel filter", "Cheap to replace, and worth doing before a fresh engine runs.", alloyFine, fl).shell = true;

  // one pipe back to the muffler
  Material pipeM = extractor;
  Soup down = tubeR(smooth({{lx - 2, 172, -162}, {lx - 6, 120, -180}, {lx - 14, 30, -206}, {-128, -52, -214}, {-230, -98, -206}, {-370, -108, -196}, {-500, -110, -194}}, 10), [](float) { return 25.5f; }, 28);
  down.add(ringCyl(33, 25, 10, 2, 32).on(aim({lx - 2, 166, -165}, {0.06f, -1, -0.36f})));
  B.add("Engine pipe", "Meets the manifold at a ball joint. Its nuts take 30 lb-ft.", pipeM, down).hot = true;
  muffler(B, 26);
}

void ignition(Builder& B) {
  // Production engines carry the distributor at the back of the block.
  const Vec3 base{-252, 96, 100}, dir = norm(Vec3{0, 0.93f, 0.36f});
  Mat4 at = aim(base, dir);
  Soup body = lathe({{0, 0}, {17, 0}, {17, 26}, {13, 32}, {13, 62}, {22, 72}, {38, 78}, {42, 84}, {42, 104}, {40, 106}, {0, 106}}, 44).on(at);
  body.add(cyl(26, 15, 4, 36).on(at * aim({44, 88, 14}, {1, 0, 0.32f}))); body.add(box({38, 88, 12}, {26, 8, 14}, 2).on(at));
  B.add("Distributor", k245 ? "Sends the spark round in the order 1-5-3-6-2-4. Clamp bolt: 200 lb-in. Mark where the rotor points before you pull it out." : "Sends the spark round in the order 1-5-3-6-2-4.", alloy, body).shell = true;
  Material bake1{{0.17f, 0.030f, 0.014f}, 0, 0.20f, Plain, {0.25f, 0.05f, 0.03f}};
  Soup cap = lathe({{0, 104}, {41, 104}, {42, 107}, {41, 128}, {36, 138}, {26, 142}, {0, 142}}, 44).on(at);
  std::vector<Vec3> tower;
  Soup boots;
  for (int k = 0; k < 7; k++) {
    float a = (k * 60 + 20) * D2R, r = k == 6 ? 0.f : 27.f;
    Vec3 q{r * std::cos(a), 134, r * std::sin(a)};
    cap.add(cyl(8, 26, 1.5f, 18).on(at * T(q)));
    boots.add(lathe({{0, 0}, {9.5f, 0}, {9.5f, 12}, {6, 20}, {5, 30}, {0, 30}}, 18).on(at * T(q + Vec3{0, 20, 0})));
    tower.push_back(mulP(at, q + Vec3{0, 46, 0}));
  }
  B.add("Distributor cap", "", bake1, cap).shell = true;

  Material lead{{0.055f, 0.085f, 0.20f}, 0, 0.42f, Rubber, {0.1f, 0.1f, 0.2f}};
  Soup leads, plugM, plugC;
  for (int c = 0; c < 6; c++) {
    Vec3 tip{cylX(c), 259, 34}, d = norm(Vec3{0, 0.60f, 0.80f});
    plugM.add(cyl(6.5f, 26, 0.5f, 18).on(aim(tip, d)));
    plugM.add(bolt(20, 12, true).on(aim(tip + d * 58, d)));
    plugC.add(lathe({{0, 0}, {7.5f, 0}, {7.5f, 8}, {6, 12}, {5, 30}, {0, 30}}, 20).on(aim(tip + d * 70, d)));
    boots.add(lathe({{0, 0}, {9.5f, 0}, {10, 4}, {9, 26}, {6, 34}, {0, 34}}, 20).on(aim(tip + d * 84, d)));
  }
  for (int k = 0; k < 6; k++) {
    int c = sim::kFiringOrder[k] - 1;
    Vec3 e = Vec3{cylX(c), 259, 34} + norm(Vec3{0, 0.60f, 0.80f}) * 116, s = tower[(k + 2) % 6];
    float span = std::fabs(e.x - s.x), lift = 26 + span * 0.085f;
    Vec3 up1 = s + dir * (26 + 5.f * (k % 3)), over = lerp(s, e, 0.5f) + Vec3{0, lift + 16, 24 + 7.f * (k % 3)};
    leads.add(tube(smooth({s, up1, over, e + Vec3{0, 26, 26}, e}, 14), 4, 12));
  }
  // coil
  Vec3 cb{-156, 176, 128};
  Soup coil = lathe({{0, 0}, {24, 0}, {27, 3}, {27, 98}, {28.5f, 100}, {28.5f, 104}, {0, 104}}, 40).on(T(cb));
  B.add("Ignition coil", "Steps the battery's 12 volts up to the many thousands the plugs need.", alloyFine, coil).shell = true;
  Soup ct = lathe({{0, 100}, {25, 100}, {22, 112}, {11, 118}, {10, 134}, {0, 134}}, 36).on(T(cb));
  ct.add(ringCyl(30, 27, 16, 1).on(T(cb + Vec3{0, 40, 0}))); ct.add(box(cb + Vec3{0, 48, -20}, {34, 16, 24}, 3));
  B.add("Ignition coil", "", black, ct).shell = true;
  leads.add(tube(smooth({cb + Vec3{0, 130, 0}, cb + Vec3{-4, 168, 4}, {-206, 330, 178}, tower[6] + dir * 26, tower[6]}, 14), 4, 12));
  B.add("Plug leads", "", lead, leads).shell = true;
  B.add("Plug boots", "", rubber, boots).shell = true;
  B.add("Spark plugs", k245 ? "14 mm thread, 275 lb-in, which is about 23 lb-ft." : "", zinc, plugM).shell = true;
  Material cer{{0.82f, 0.81f, 0.78f}, 0, 0.12f, Plain, {0.9f, 0.9f, 0.9f}};
  B.add("Spark plugs", k245 ? "14 mm thread, 275 lb-in, which is about 23 lb-ft." : "", cer, plugC).shell = true;
}

void ancillaries(Builder& B) {
  // oil filter, fuel pump, dipstick
  Material fil{{0.20f, 0.33f, 0.44f}, 0, 0.28f, Plain, {0.4f, 0.5f, 0.6f}};
  Mat4 fa = aim({40, 34, 118}, {0, -0.30f, 0.95f});
  Soup f = lathe({{0, 0}, {46, 0}, {48, 3}, {48, 112}, {45, 120}, {34, 126}, {0, 128}}, 56);
  for (int k = 0; k < 12; k++) f.add(box({0, 112, 0}, {4, 20, 94.6f}, 1.6f).on(RY(k * 15 * D2R)));
  B.add("Oil filter", k245 ? "Screws onto the right side of the block. Fill the engine with oil before its first start." : "", fil, f.on(fa)).shell = true;
  Soup fp;
  Mat4 pa = aim({214, 18, 116}, {0, 0.05f, 1});
  fp.add(box({0, 8, 0}, {74, 16, 46}, 6).on(pa));
  fp.add(lathe({{0, 0}, {26, 0}, {30, 4}, {38, 8}, {38, 16}, {30, 20}, {28, 40}, {22, 46}, {0, 48}}, 40).on(T(214, 0, 150)));
  fp.add(tube({{180, 34, 150}, {160, 34, 150}}, 6, 14));
  for (int k = 0; k < 6; k++) fp.add(bolt(8, 5).on(T(214, 14, 150) * RY(k * 60 * D2R) * T(33, 0, 0)));
  B.add("Fuel pump", k245 ? "Mechanical, worked by its own lobe on the camshaft. Bolts: 30 lb-ft." : "Mechanical, worked by its own lobe on the camshaft.", alloy, fp).shell = true;
  Soup dip;
  dip.add(tube(smooth({{118, 20, 116}, {120, 120, 134}, {122, 210, 128}, {122, 300, 122}}, 8), 4.5f, 12));
  dip.add(tube(smooth({{122, 298, 122}, {122, 326, 121}, {134, 342, 120}, {146, 326, 119}, {134, 312, 119}, {124, 322, 120}}, 8), 2.4f, 10));
  B.add("Dipstick", "", zinc, dip).shell = true;

  // alternator
  const Vec3 ac{330, 108, 214};
  Soup ah;
  Mat4 aa = aim(ac, {1, 0, 0});
  ah.add(lathe({{0, -66}, {34, -66}, {52, -58}, {62, -46}, {64, -40}, {64, -16}, {60, -16}}, 56).on(aa));
  ah.add(lathe({{60, 14}, {64, 14}, {64, 34}, {56, 46}, {34, 52}, {0, 52}}, 56).on(aa));
  for (int k = 0; k < 16; k++) { ah.add(box({0, 44, 48}, {9, 7, 26}, 2).on(aa * RY(k * 22.5f * D2R))); }
  ah.add(box({ac.x + 24, ac.y - 74, ac.z - 8}, {20, 34, 34}, 6)); ah.add(box({ac.x + 24, ac.y + 72, ac.z - 14}, {16, 32, 26}, 5));
  B.add("Alternator", k245 ? "Bracket bolts: 30 lb-ft. Mounting nut: 240 lb-in." : "", alloy, ah).shell = true;
  Soup st = lathe({{58, -17}, {65, -17}, {65, 15}, {58, 15}}, 56).on(aa);
  for (int k = 0; k < 4; k++) st.add(cyl(3.4f, 92, 1, 10).on(aa * RY((k * 90 + 45) * D2R) * T(66, -48, 0)));
  B.add("Alternator", "", forged, st).shell = true;
  Soup ap = lathe({{0, 56}, {38, 56}, {40, 58}, {33, 65}, {40, 72}, {38, 74}, {20, 74}, {18, 78}, {0, 78}}, 48).on(RX(0));
  for (int k = 0; k < 10; k++) ap.add(box({46, 53, 0}, {30, 2.5f, 13}, 1).on(RY(k * 36 * D2R) * RX(0.5f)));
  ap.add(cyl(56, 2.5f, 0.6f, 48).on(T(0, 49.5f, 0))); ap.add(bolt(20, 9).on(T(0, 77, 0)));
  Part& pl = B.add("Alternator pulley", "", zinc, ap.on(aim({}, {1, 0, 0}))); pl.move = Move::Alternator; pl.shell = true;
  Soup br;
  br.add(extrude(roundCorners({{100, 300}, {112, 292}, {ac.z + 12, ac.y + 76}, {ac.z - 2, ac.y + 60}, {86, 274}, {80, 296}}, 6, 4), 6, 1).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {352, 0, 0})).orient());
  br.add(box({348, 44, 160}, {14, 26, 118}, 4)); br.add(box({300, 40, 158}, {14, 24, 112}, 4));
  B.add("Alternator brackets", "", black, br).shell = true;

  // pump pulley and fan
  Soup wpP = lathe({{0, 22}, {20, 22}, {24, 20}, {58, 20}, {64, 0}, {66, 2}, {58, 10}, {66, 18}, {64, 21}, {62, 26}, {26, 26}, {22, 40}, {0, 40}}, 64);
  Part& wp = B.add("Water pump pulley", "", black, wpP.on(aim({420, 0, 0}, {1, 0, 0}))); wp.move = Move::Pump;
  Material fanM{{0.78f, 0.77f, 0.72f}, 0, 0.34f, Plain, {0.8f, 0.8f, 0.7f}};
  Soup fan = cyl(40, 7, 2, 40).on(aim({462, 0, 0}, {1, 0, 0}));
  for (int k = 0; k < 4; k++) {
    std::vector<Path> rg;
    for (int j = 0; j <= 10; j++) {
      float t = j / 10.f, y = 24 + t * 162, w = 30 + 34 * t, tw = lerp(0.62f, 0.40f, t), th = 2.6f;
      if (j == 10) w *= 0.84f;
      Path r;
      for (Vec2 q : roundCorners({{-w / 2, -th}, {w / 2, -th}, {w / 2, th}, {-w / 2, th}}, 2.2f, 3)) {
        float camber = -0.0032f * (q.x * q.x - w * w / 4);
        Vec2 v{q.x, q.y + camber};
        r.push_back({466 + v.x * std::sin(tw) + v.y * std::cos(tw), y, v.x * std::cos(tw) - v.y * std::sin(tw)});
      }
      rg.push_back(r);
    }
    fan.add(loft(rg, true, true).on(RX(k * 90 * D2R)));
  }
  Part& fn = B.add("Cooling fan", "", fanM, fan); fn.move = Move::Pump;
  Soup fb;
  for (int k = 0; k < 4; k++) fb.add(bolt(13, 8).on(RX((k * 90 + 45) * D2R) * aim({468, 25, 0}, {1, 0, 0})));
  Part& fbp = B.add("Fan bolts", "", zinc, fb); fbp.move = Move::Pump;

  // V-belt round crank, pump and alternator
  auto bp = beltPath({{{0, 0}, 74}, {{ac.z, ac.y}, 37}, {{0, 192}, 62}}, 22);
  std::vector<Path> rg;
  for (auto& q : bp) {
    auto P = [&](float x, float r) { Vec2 v = q.p + q.n * r; return Vec3{430 + x, v.y, v.x}; };
    rg.push_back({P(-6, 3), P(6, 3), P(3.6f, -6), P(-3.6f, -6)});
  }
  B.add("Fan belt", "", rubber, loft(rg, false, false, true));

  // bell housing
  auto ring = [](float x, float w, float up, float dn, float sq) {
    Path r;
    for (int k = 0; k < 56; k++) {
      float a = 2 * kPiF * k / 56, c = std::cos(a), s = std::sin(a);
      float R = std::pow(std::pow(std::fabs(c), sq) + std::pow(std::fabs(s), sq), -1 / sq);
      r.push_back({x, s * R * (s > 0 ? up : dn) + 4, c * R * w});
    }
    return r;
  };
  auto shellOf = [&](float t) {
    return std::vector<Path>{ring(-348, 186 - t, 192 - t, 176 - t, 2.6f), ring(-362, 188 - t, 194 - t, 178 - t, 2.5f), ring(-392, 184 - t, 188 - t, 176 - t, 2.4f),
                             ring(-440, 158 - t, 158 - t, 158 - t, 2.2f), ring(-496, 118 - t, 116 - t, 122 - t, 2.05f), ring(-534, 104 - t, 104 - t, 108 - t, 2)};
  };
  Soup bh = loft(shellOf(0), true, true), bi = loft(shellOf(7), true, true).orient().flip(), solid = bh;
  solid.add(bi);
  Soup vis = loft(shellOf(0), false, true).orient();
  { Soup o = loft(shellOf(0), false, false), i2 = loft(shellOf(7), false, false); (void)o; vis = loft(shellOf(0), true, true); }
  Soup drop;
  auto noFront = [](const Soup& q) { Soup r; for (size_t i = 0; i < q.p.size(); i += 3) if (!(q.p[i].x > -348.5f && q.p[i + 1].x > -348.5f && q.p[i + 2].x > -348.5f)) r.tri(q.p[i], q.p[i + 1], q.p[i + 2]); return r; };
  drop.add(noFront(vis));
  { Material dark = alloy; dark.color = {0.30f, 0.30f, 0.31f}; dark.rough = 0.6f; Part& q = B.add("Bell housing", "", dark, noFront(bi)); q.shell = q.noCap = true; }
  Soup plate = extrude([&] { Poly p; for (Vec3 v : ring(0, 190, 196, 180, 2.6f)) p.push_back({v.z, v.y}); return p; }(), 5, 1).on(basis({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {-341, 0, 0}));
  B.add("Engine back plate", "", black, plate).shell = true;
  for (int k = 0; k < 10; k++) {
    float a = k * 36 * D2R;
    Soup rib = box({-420, 0, 0}, {150, 8, 10}, 3);
    Vec3 dirv{0, std::sin(a), std::cos(a)};
    rib = box({0, 0, 0}, {140, 7, 14}, 3).on(T(-436, 4 + dirv.y * 158, dirv.z * 158) * RX(-a) * RY(-0.50f));
    drop.add(rib); solid.add(rib);
  }
  Part& bhp = B.add("Bell housing", k245 ? "Bolts to the block at 50 lb-ft for the 7/16 in ones and 30 lb-ft for the 3/8 in ones." : "Clutch and flywheel spin inside. The four-speed gearbox bolts on behind.", alloy, drop);
  bhp.shell = true; bhp.solid = bake(solid); bhp.hasSolid = true;
  Soup bb;
  for (int k = 0; k < 10; k++) { float a = (k * 36 + 18) * D2R; bb.add(bolt(14, 9).on(aim({-366, 4 + std::sin(a) * 197, std::cos(a) * 197 * 0.98f}, {-1, 0, 0}))); }
  (void)bb;
  Soup ge = lathe({{0, 0}, {92, 0}, {96, 3}, {96, 12}, {70, 14}, {42, 16}, {40, 40}, {0, 40}}, 56).on(aim({-534, 0, 0}, {-1, 0, 0}));
  ge.add(cyl(16, 70, 1, 24).on(aim({-560, 0, 0}, {-1, 0, 0})));
  B.add("Gearbox input", "", steel, ge);

  // starter motor, tucked under the extractors
  Soup sm = lathe({{0, 0}, {30, 0}, {38, 6}, {38, 128}, {34, 134}, {30, 150}, {0, 150}}, 40).on(aim({-196, 0, -146}, {-1, 0, 0}));
  Soup so = cyl(20, 84, 4, 32).on(aim({-220, 50, -136}, {-1, 0, 0}));
  B.add("Starter motor", k245 ? "Mounting bolts: 50 lb-ft." : "", black, sm.add(so));

  // display stand, like the ones in the museum photos
  const char* standName = k245 ? "Engine mounts" : "Display stand";
  const char* standNote = k245 ? "On a stand here. In the car, front mounts: 50 lb-ft to the block, 35 to the bracket, 75 to the frame. Rear mount: 35." : "";
  Soup sd, cas, nearLeg;
  auto beamTo = [&](Soup& to, Vec3 a, Vec3 b, float w = 32) {
    Vec3 d = b - a, m = (a + b) * 0.5f;
    to.add(box({0, 0, 0}, {w, len(d), w}, 3).on(aim(m, d)));
  };
  auto beam = [&](Vec3 a, Vec3 b) { beamTo(sd, a, b); };
  for (float z : {-1.f, 1.f}) {
    Soup& leg = z > 0 ? nearLeg : sd;
    beamTo(leg, {110, -470, z * 214}, {110, -20, z * 214});
    leg.add(box({110, -16, z * 172}, {80, 14, 112}, 3)); leg.add(box({110, -16, z * 128}, {80, 60, 14}, 3));
    beam({-480, -470, z * 214}, {-480, -170, z * 214});
    beam({-560, -470, z * 214}, {330, -470, z * 214});
  }
  beam({-480, -176, -214}, {-480, -176, 214}); sd.add(box({-480, -138, 0}, {60, 50, 120}, 4));
  beam({110, -470, -214}, {110, -470, 214}); beam({-480, -470, -214}, {-480, -470, 214});
  for (float x : {-535.f, 300.f}) for (float z : {-214.f, 214.f}) {
    cas.add(cyl(30, 24, 5, 32).on(aim({x, kFloorY + 30, z - 12}, {0, 0, 1})));
    sd.add(box({x, kFloorY + 48, z}, {52, 10, 40}, 2)); sd.add(box({x, kFloorY + 34, z + 17}, {20, 34, 4}, 1)); sd.add(box({x, kFloorY + 34, z - 17}, {20, 34, 4}, 1));
  }
  B.add(standName, standNote, black, sd).stand = true;
  { Part& nl = B.add(standName, standNote, black, nearLeg); nl.stand = nl.shell = true; }
  B.add("Castors", "", rubber, cas).stand = true;
}

void gasAndRoom(Builder& B) {
  Material g; g.pattern = GasGlow;
  Material sp; sp.pattern = SparkGlow;
  Poly dome = {{0, 0}, {48.8f, 0}, {48.8f, 1}};
  for (int k = 0; k <= 10; k++) { float r = 48.8f * (1 - k / 10.f); dome.push_back({r, 1 + 0.001f}); }
  for (int c = 0; c < 6; c++) {
    Part& p = B.add("", "", g, cyl(48.6f * kBoreK, 1, 0, 48)); p.move = Move::Gas; p.idx = c; p.inside = true;
    Part& q = B.add("", "", sp, cyl(6, 12, 5, 16).on(T(cylX(c), 254, 30))); q.move = Move::Spark; q.idx = c; q.inside = true;
  }
  // a studio with a curved wall, painted like the old Pacer air cleaner
  Poly prof = {{0, kFloorY}, {2500, kFloorY}};
  for (int k = 1; k <= 10; k++) { float a = kPiF / 2 * k / 10; prof.push_back({2500 + 900 * std::sin(a), kFloorY + 900 * (1 - std::cos(a))}); }
  prof.push_back({3400, 3200});
  Material wall{kBlack ? Vec3{0.0075f, 0.0075f, 0.0080f} : kWhite ? Vec3{2.05f, 2.05f, 2.04f} : k245 ? Vec3{0.028f, 0.150f, 0.330f} : Vec3{0.66f, 0.315f, 0.018f}, 0, 0.75f, Wall, {}};
  Soup room = lathe(prof, 160).flip();
  Part& r = B.add("", "", wall, room, 60); r.stand = true;
}
}  // namespace

Model buildModel() {
  Builder B;
  B.m.parts.reserve(400);
  block(B); head(B); coverAndFront(B); bottomEnd(B); valvetrain(B);
  if (k245) carterAndIron(B); else webersAndExtractors(B);
  ignition(B); ancillaries(B); gasAndRoom(B);
  return std::move(B.m);
}

Mat4 partTransform(const Part& p, double th, float throttle, const Model& M) {
  auto lift = [&](int id) {
    int c = id / 2; bool ex = id & 1;
    return (float)sim::valveLift(th - sim::kFireAt[c], !ex) * 1000;
  };
  float t = (float)(th * kPiF / 180);
  switch (p.move) {
    case Move::Crank: return mm(RX(-t));
    case Move::Cam: return mm(T(0, kCamY, kCamZ) * RX(-t / 2));
    case Move::Piston: case Move::Rod: {
      float a = (float)((th - sim::kFireAt[p.idx]) * kPiF / 180);
      float y = kDeck - 0.6f - kPinToCrown - (float)sim::pistonFromTdc(a) * 1000;
      Mat4 m = T(cylX(p.idx), y, 0);
      if (p.move == Move::Rod) m = m * RX(std::asin(kThrow * std::sin(a) / kRodL));
      return mm(m);
    }
    case Move::Valve: { ValveGeo v = valveGeo(p.idx / 2, p.idx & 1); return mm(T(v.axis * -lift(p.idx))); }
    case Move::Retainer: { ValveGeo v = valveGeo(p.idx / 2, p.idx & 1); return mm(T(v.axis * -lift(p.idx))); }
    case Move::Spring: {
      ValveGeo v = valveGeo(p.idx / 2, p.idx & 1);
      float k = 1 - lift(p.idx) / 38;
      return mm(aim(v.seat, v.axis) * T(0, 72 * (1 - k), 0) * S(1, k, 1));
    }
    case Move::Rocker: {
      ValveGeo v = valveGeo(p.idx / 2, p.idx & 1);
      return mm(aim(v.seat, v.axis) * T(0, 121.5f, 41) * RX(-std::atan(lift(p.idx) / 41) + 0.07f));
    }
    case Move::Pushrod: case Move::Lifter: return mm(T(0, lift(p.idx) / kRatio, 0));
    case Move::Chain: {
      double s = std::fmod(p.idx * (double)M.chainLen / kChainLinks + th * sim::kPi / 180 * 25.2, (double)M.chainLen);
      const auto& c = M.chain;
      size_t n = c.size(), i = 0;
      while (i + 1 < n && c[i + 1].s < s) i++;
      Vec2 a = c[i].p, b = i + 1 < n ? c[i + 1].p : c[0].p;
      float l = std::max(1e-4f, len(b - a)), f = clampf(((float)s - c[i].s) / l, 0, 1);
      Vec2 q = a + (b - a) * f, d = (b - a) * (1 / l);
      Vec3 x{0, d.y, d.x}, z{1, 0, 0};
      return mm(basis(x, cross(z, x), z, {365, q.y, q.x}));
    }
    case Move::Pump: return mm(T(0, 192, 0) * RX(-t * 1.19f));
    case Move::Alternator: return mm(T(330, 108, 214) * RX(-t * 2));
    case Move::Throttle: {
      if (k245) return mm(T(-80, 366, -170) * RX(-0.5f + throttle * 1.25f));
      const float x[3] = {135, -89, -313};
      return mm(T(x[p.idx], 312, -212) * RX(-0.5f + throttle * 1.25f));
    }
    case Move::Gas: {
      float a = (float)((th - sim::kFireAt[p.idx]) * kPiF / 180);
      float y = kDeck - 0.4f - (float)sim::pistonFromTdc(a) * 1000;
      return mm(T(cylX(p.idx), y, 0) * S(1, std::max(3.f, kDeck + 13 - y), 1));
    }
    default: return Mat4{};
  }
}
#endif
