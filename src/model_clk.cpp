// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// 2004 Mercedes CLK 240: the M112 E26, a 2.6 litre 90 degree V6. Cylinders 1 to 3 are the right bank (+Z), 4 to 6 the left.
// Bore, stroke, valve sizes, firing order and layout are the real ones. Rod length, cylinder spacing, cam timing and the
// castings' exact shapes are estimated.
#ifdef ENGINE_CLK
#include "kit.hpp"
using namespace kit;

namespace {
const float R = 44.95f, kDeck = 215, kThrow = 34.1f, kRodL = 148.5f, kCrown = 31.8f, kPitch = 106, kOff = 11;
const float X0 = -178, X1 = 178, kRoof = 95, r2 = 0.70710678f, kLean = 17;
const float kCamY = 307, kCamZ = 2, kBase = 17, kPivY = 333, kTip = 100, kHeadTop = 300, kChainX = 192, kCrankSp = 25.8f, kBalY = 124, kBeltX = 246;
const float mains[4] = {159, 53, -53, -159};
struct Wheel { float z, y, r; };
const Wheel crankP{0, 0, 78}, altP{205, -15, 29}, idler{165, 108, -34}, waterP{30, 160, 58}, steerP{-75, 250, 50}, acP{-200, -25, 56};

int bank(int c) { return c / 3; }
float cylX(int c) { return kPitch * (1 - c % 3) + (bank(c) ? -kOff : kOff); }
float offX(int b) { return b ? -kOff : kOff; }
float phi(int b) { return (b ? -45 : 45) * D2R; }
// Each bank is drawn standing upright with its exhaust side at +Z, then leaned over; the left one is a mirror image.
Mat4 lean(int b) { return b ? RX(-45 * D2R) * S(1, 1, -1) : RX(45 * D2R); }
Vec3 at(int b, Vec3 v) { return mulP(lean(b), v); }

Material mag{{0.44f, 0.44f, 0.45f}, 1, 0.50f, CastAlloy, {0.66f, 0.66f, 0.67f}};
Material plastic{{0.016f, 0.016f, 0.017f}, 0, 0.42f, Plain, {0.05f, 0.05f, 0.05f}};
Material castAlloy{{0.66f, 0.66f, 0.67f}, 1, 0.46f, CastAlloy, {0.60f, 0.60f, 0.615f}};
Material headAlloy{{0.74f, 0.74f, 0.75f}, 1, 0.42f, CastAlloy, {0.76f, 0.76f, 0.76f}};

Material satinAlloy{{0.50f, 0.50f, 0.51f}, 1, 0.52f, CastAlloy, {0.72f, 0.72f, 0.73f}};
Material pistonC{{0.56f, 0.56f, 0.58f}, 1, 0.44f, Machined, {0.72f, 0.72f, 0.73f}};

// Three valves: 0 and 1 are the intakes, on the valley side; 2 is the exhaust.
struct Valve { Vec3 seat, axis; float r; };
Valve valveOf(int c, int k) {
  float s = std::sin(kLean * D2R), q = std::cos(kLean * D2R);
  if (k == 2) return {{cylX(c), kDeck + 8.5f, 21}, {0, q, s}, 20.5f};
  return {{cylX(c) + (k ? -19.5f : 19.5f), kDeck + 8.5f, -17}, {0, q, -s}, 18};
}
Vec3 plugTip(int c, int k) { return {cylX(c) + (k ? -27.f : 27.f), kDeck + 6, 22}; }
const Vec3 plugDir = norm(Vec3{0, 0.82f, 0.57f});
std::vector<float> bores(int b) { return {cylX(b * 3), cylX(b * 3 + 1), cylX(b * 3 + 2)}; }
bool onPlane(Vec3 a, Vec3 b, Vec3 c, float y) {
  for (float s : {1.f, -1.f}) if (std::fabs((a.y + s * a.z) * r2 - y) < 0.05f && std::fabs((b.y + s * b.z) * r2 - y) < 0.05f && std::fabs((c.y + s * c.z) * r2 - y) < 0.05f) return true;
  return false;
}

void block(Builder& B) {
  auto P = [](float y, float z) { return Vec2{(y + z) * r2, (y - z) * r2}; };        // upright bank coordinates to (z, y)
  Poly o = {{-112, -62}, {-97, -62}, {-(kRoof + 47) * r2, (kRoof - 47) * r2}, {-(kRoof - 47) * r2, (kRoof + 47) * r2}, {(kRoof - 47) * r2, (kRoof + 47) * r2}, {(kRoof + 47) * r2, (kRoof - 47) * r2}, {97, -62}, {112, -62},
            {112, -50}, {104, -44}, {106, 4}, {114, 30}, P(114, 60), P(kDeck, 60), P(kDeck, -56), P(158, -56)};
  for (Vec2 v : {P(158, -56), P(kDeck, -56), P(kDeck, 60), P(114, 60), Vec2{114, 30}, Vec2{106, 4}, Vec2{104, -44}, Vec2{112, -50}}) o.push_back({-v.x, v.y});
  Soup s, in, bore, all = without(extrudeX(o, X0, X1), [](Vec3 a, Vec3 b, Vec3 c) { return onPlane(a, b, c, kDeck) || onPlane(a, b, c, kRoof); });
  for (size_t i = 0; i < all.p.size(); i += 3) {
    Vec3 a = all.p[i], b = all.p[i + 1], c = all.p[i + 2];
    bool end = std::fabs(a.x - b.x) < 0.1f && std::fabs(b.x - c.x) < 0.1f;
    auto inC = [](Vec3 v) { return std::fabs(v.z) < 100.6f && v.y < 100.6f; };
    (!end && inC(a) && inC(b) && inC(c) ? in : s).tri(a, b, c);
  }
  for (int b = 0; b < 2; b++) {
    s.add(holedPlate(X0, X1, -56, 60, kDeck, bores(b), R, 56), lean(b));
    in.add(holedPlate(X0, X1, -47, 47, kRoof, bores(b), R, 56).flip(), lean(b));
    for (float x : bores(b)) bore.add(lathe({{R, kRoof}, {R, kDeck}}, 56).flip().on(T(x, 0, 0)), lean(b));
  }
  Poly web = {{-96, -60}, {-99, 33}, {-33, 101}, {33, 101}, {99, 33}, {96, -60}, {68, -60}, {52, -2}, {33, -2}};
  for (int k = 1; k < 12; k++) web.push_back({33 * std::cos(k * kPiF / 12), -2 + 33 * std::sin(k * kPiF / 12)});
  for (Vec2 v : {Vec2{-33, -2}, Vec2{-52, -2}, Vec2{-68, -60}}) web.push_back(v);
  std::reverse(web.begin(), web.end());
  for (float x : mains) in.add(extrudeX(web, x - 11, x + 11));
  for (int b = 0; b < 2; b++) {                                              // ribs along the outside of each bank
    for (float x : {150.f, 53.f, -53.f, -150.f}) s.add(box({x, 160, 60}, {11, 96, 12}, 4), lean(b));
    s.add(box({0, 196, 61}, {350, 9, 10}, 3), lean(b)); s.add(box({0, 128, 61}, {350, 9, 10}, 3), lean(b));
    for (float x : {150.f, 100.f, 50.f, 0.f, -50.f, -100.f, -150.f}) s.add(box({x, -18, b ? -106.f : 106.f}, {9, 66, 10}, 3));
    s.add(box({40, -4, b ? -114.f : 114.f}, {92, 62, 20}, 6));               // engine mount pads
  }
  s.add(ringCyl(187, 150, 13, 2, 96).on(aim({X0 + 2, 0, 0}, {-1, 0, 0})));   // flange for the gearbox
  Part& p = B.add("Engine block", "Light alloy, two banks of three at 90 degrees. Bore 89.9 mm and stroke 68.2 mm make 2,597 cc: the badge says 240, but the engine is a 2.6.", castAlloy, s);
  p.shell = p.hasSolid = true;
  { Soup whole = s; whole.add(in); whole.add(bore); p.solid = bake(whole); }
  Part& pi = B.add("Crankcase", "", castAlloy, in); pi.shell = pi.noCap = true;
  Part& pb = B.add("Cylinder bore", "The bore surface is a hard silicon alloy instead of iron. It lasts very well, but it doesn't like ordinary honing.", honed, bore); pb.shell = pb.noCap = true;

  Poly cp;
  for (int k = 0; k <= 12; k++) cp.push_back({33 * std::cos(kPiF + k * kPiF / 12), -2 + 33 * std::sin(kPiF + k * kPiF / 12)});
  for (Vec2 v : {Vec2{60, -2}, Vec2{60, -30}, Vec2{42, -52}, Vec2{-42, -52}, Vec2{-60, -30}, Vec2{-60, -2}}) cp.push_back(v);
  Soup caps, bolts;
  for (float x : mains) { caps.add(extrudeX(cp, x - 10, x + 10, 1.2f)); for (float z : {-47.f, 47.f}) bolts.add(bolt(14, 9), aim({x, -36, z}, {0, -1, 0})); }
  B.add("Main bearing caps", "Four main bearings for six cylinders. A V6 crank is short, so it stays stiff.", forged, caps).inside = true;
  B.add("Main cap bolts", "", steel, bolts).inside = true;
}

void heads(Builder& B) {
  const float H = 12.5f, Rs = (R * R + H * H) / (2 * H);
  const Poly o = {{-62, kDeck}, {66, kDeck}, {66, 222}, {74, 236}, {76, 270}, {70, 284}, {70, kHeadTop}, {60, kHeadTop}, {60, 264}, {-58, 264}, {-58, kHeadTop}, {-66, kHeadTop}, {-66, 285}, {-74, 272}, {-74, 234}, {-66, 222}};
  Soup s, in, solid, seats, guides, bolts;
  for (int b = 0; b < 2; b++) {
    const float x0 = offX(b) - 166, x1 = offX(b) + 166;
    Soup a = skin(o, x0, x1, {kDeck}), v = extrudeX(o, x0, x1), n;
    a.add(holedPlate(x0, x1, -62, 66, kDeck, bores(b), R, 56).flip());
    for (int c = b * 3; c < b * 3 + 3; c++) {
      Poly prof;
      for (int k = 0; k <= 22; k++) { float r = R * (1 - k / 22.f); prof.push_back({r, kDeck + std::sqrt(Rs * Rs - r * r) - (Rs - H)}); }
      Soup dome = lathe(prof, 72).flip().on(T(cylX(c), 0, 0)), shut = dome;
      shut.add(lathe({{0, kDeck}, {R, kDeck}}, 72).on(T(cylX(c), 0, 0))); shut.orient(); shut.flip();
      v.add(shut);
      n.add(without(dome, [&](Vec3 p, Vec3 q, Vec3 w) {
        Vec3 m = (p + q + w) * (1 / 3.f);
        for (int k = 0; k < 3; k++) { Valve f = valveOf(c, k); Vec3 d = m - f.seat; if (len(d - f.axis * dot(d, f.axis)) < f.r - 2.2f) return true; }
        return false; }));
      for (int k = 0; k < 3; k++) {
        Valve f = valveOf(c, k); const float x = f.seat.x, m = cylX(c) + (x - cylX(c)) * 0.5f, r = k == 2 ? 17.5f : 14.8f;
        Path pp = k == 2 ? smooth({f.seat, f.seat + f.axis * 15, {x, 251, 45}, {x, 257, 60}, {x, 257, 79}}, 8)
                         : smooth({f.seat, f.seat + f.axis * 15, {lerp(x, m, 0.5f), 250, -42}, {m, 259, -60}, {m, 262, -77}}, 8);
        n.add(tube(pp, r, 28, false).flip()); v.add(tube(pp, r, 28, true).orient().flip());
        seats.add(ringCyl(f.r + 1.8f, f.r - 3.2f, 5, 1, 40).on(aim(f.seat - f.axis * 0.5f, f.axis)), lean(b));
        guides.add(ringCyl(6.5f, 3.4f, 34, 1, 20).on(aim(f.seat + f.axis * 14, f.axis)), lean(b));
      }
    }
    Soup deco;
    for (float x : {x0 + 5, x1 - 5}) deco.add(box({x, 282, 1}, {10, 36, 122}, 2));
    for (int c = b * 3; c < b * 3 + 3; c++) {
      deco.add(box({cylX(c), 257, 75}, {58, 48, 10}, 5)); deco.add(box({cylX(c), 262, -74}, {66, 42, 10}, 5));
      for (int k = 0; k < 2; k++) deco.add(cyl(14.5f, 60, 3, 28).on(aim(plugTip(c, k) + plugDir * 26, plugDir)));
    }
    for (float x : {x0 + 14, offX(b) + 53, offX(b) - 53, x1 - 14}) deco.add(box({x, 252, 73}, {12, 56, 9}, 4));
    a.add(deco); v.add(deco);
    s.add(a, lean(b)); solid.add(v, lean(b)); in.add(n, lean(b));
  }
  Part& p = B.add("Cylinder head", "Alloy, with one camshaft in each. Intake ports face the middle of the V and exhaust ports face outwards.", headAlloy, s); p.shell = p.hasSolid = true; p.solid = bake(solid);
  Part& q = B.add("Combustion chamber", "Three valves and two spark plugs in every cylinder. The second plug fires a moment after the first, which burns the fuel more smoothly.", castAlloy, in); q.shell = q.noCap = true;
  B.add("Valve seats", "", steel, seats).inside = true; B.add("Valve guides", "", brass, guides).inside = true;
}

void covers(Builder& B) {
  const Poly out = roundCorners({{-68, 300}, {-68, 306}, {-60, 309}, {-58, 340}, {-42, 364}, {-18, 371}, {20, 371}, {44, 364}, {60, 340}, {62, 309}, {70, 306}, {70, 300}}, 6, 4);
  Soup s, solid, bolts, br, brb, seal;
  for (int b = 0; b < 2; b++) {
    const float x0 = offX(b) - 168, x1 = offX(b) + 168;
    auto ring = [&](float x, float gap) {
      float e = 12 * smoothstepf(148, 168, std::fabs(x - offX(b)));
      Path r;
      for (Vec2 v : out) { float up = clampf((v.y - 309) / 26, 0, 1), top = clampf((v.y - 345) / 20, 0, 1), sd = v.x > 1 ? 1.f : -1.f; r.push_back({x, v.y - (e * 0.9f + gap) * top, v.x - sd * (e * 0.7f * up + gap)}); }
      return r;
    };
    std::vector<Path> o, i;
    for (int k = 0; k <= 84; k++) { float x = lerp(x0, x1, k / 84.f); o.push_back(ring(x, 0)); i.push_back(ring(clampf(x, x0 + 3, x1 - 3), 3)); }
    Soup a = loft(o, true, true), n = loft(i, true, true).orient().flip(), rib;
    for (int k = 0; k < 7; k++) rib.add(box({offX(b) + (k - 3) * 46.f, 371.5f, 0}, {5, 5, 50}, 1.8f));
    a.add(rib);
    s.add(a, lean(b)); solid.add(a, lean(b)); solid.add(n, lean(b));
    for (int k = 0; k < 5; k++) for (float z : {-64.f, 66.f}) bolts.add(bolt(10, 8).on(T(offX(b) + (k - 2) * 78.f, 305, z)), lean(b));
    br.add(box({offX(b) + (b ? 92.f : -92.f), 377, -8}, {104, 11, 54}, 4, 3), lean(b));
    seal.add(box({offX(b) + (b ? 92.f : -92.f), 371.6f, -8}, {107, 1.6f, 57}, 0.5f), lean(b));
    for (float dx : {-44.f, 0.f, 44.f}) for (float z : {-30.f, 14.f}) brb.add(bolt(8, 5).on(T(offX(b) + (b ? 92.f : -92.f) + dx, 382, z)), lean(b));
  }
  Part& p = B.add("Valve cover", "Magnesium, so it is light but easy to crack. Tighten the bolts to 9 Nm and no more. Gaskets: left A1120160221, right A1120160321.", mag, s, 50); p.shell = p.hasSolid = true; p.solid = bake(solid);
  B.add("Valve cover bolts", "9 Nm at most. Go round in a pattern, a little at a time.", zinc, bolts).shell = true;
  B.add("Breather cover", "A favourite place for these engines to leak oil. There is no gasket: it is sealed with Loctite 5970.", mag, br).shell = true;
  B.add("Breather cover sealant", "Loctite 5970. Clean off every trace of the old sealant first.", black, seal).shell = true;
  B.add("Breather cover bolts", "M5 x 18, tightened to 4 Nm. That is barely more than finger tight.", zinc, brb).shell = true;
}

void bottomEnd(Builder& B) {
  Soup webs, js, mid;
  const Poly w = crankWeb(kThrow, 29, 74);
  for (int k = 0; k < 3; k++) {
    const float xc = kPitch * (1 - k), aR = (float)sim::kFireAt[k] * D2R + phi(0), aL = (float)sim::kFireAt[k + 3] * D2R + phi(1);
    webs.add(extrude(w, 17, 2.2f).on(RX(aR) * facing(xc + 39))); webs.add(extrude(w, 17, 2.2f).on(RX(aL) * facing(xc - 22)));
    js.add(cyl(24, 23, 0.5f, 40).on(RX(aR) * aim({xc + 1, kThrow, 0}, {1, 0, 0}))); js.add(cyl(24, 23, 0.5f, 40).on(RX(aL) * aim({xc - 24, kThrow, 0}, {1, 0, 0})));
    webs.add(extrude(circle(29, 40, {0, kThrow}), 2.4f, 0.4f).on(RX((aR + aL) / 2) * facing(xc + 1.2f)));
  }
  js.add(axle(32, -186, 176, 1, 44)); js.add(axle(18, 176, 250, 1, 32));
  B.moving("Crankshaft", "Forged steel. Each pair of crankpins is split by 30 degrees, so the engine fires evenly every 120 degrees even though it is a 90 degree V.", forged, webs, Move::Crank);
  B.moving("Crankshaft journals", "", journal, js, Move::Crank);
  PistonSet p = makePiston(R, kCrown, 19, 11, 2);
  Soup rod = makeRod(kRodL, 11, 24, 20);
  for (int c = 0; c < 6; c++) {
    B.moving("Piston", "A short 68 mm stroke, so the piston moves slower than in most engines at the same revs.", pistonC, p.body, Move::Piston, c, 30);
    B.moving("Piston rings", "", journal, p.rings, Move::Piston, c); B.moving("Gudgeon pin", "", journal, p.pin, Move::Piston, c);
    B.moving("Connecting rod", "Forged in one piece, then cracked apart at the big end. The broken faces fit back together perfectly, so never swap the caps.", forged, rod, Move::Rod, c);
  }
  Soup fp = lathe({{0, 0}, {40, 0}, {42, 4}, {60, 6}, {128, 6}, {136, 2}, {142, 2}, {142, 7}, {134, 10}, {0, 10}}, 96).on(aim({-187, 0, 0}, {-1, 0, 0}));
  for (int k = 0; k < 8; k++) fp.add(bolt(13).on(RX(k * 45 * D2R) * aim({-197, 26, 0}, {-1, 0, 0})));
  B.moving("Drive plate", "An automatic has this thin plate instead of a flywheel. The torque converter bolts to it.", steel, fp, Move::Crank);
  B.moving("Starter ring gear", "The starter motor's pinion throws into these teeth.", forged, gear(130, 141, 147, 11).on(facing(-190)), Move::Crank, 0, 20);

  Soup hb = roller({{0, 0}, {36, 0}, {36, 6}, {60, 8}, {62, 2}, {76, 2}}, {222, 0, 0}, 80), face;
  Poly gv = {{76, 0}};
  for (int k = 0; k < 6; k++) { gv.push_back({78, 2 + k * 4.4f}); gv.push_back({75, 4.2f + k * 4.4f}); }
  gv.push_back({78, 29}); gv.push_back({70, 30}); gv.push_back({64, 22}); gv.push_back({40, 20}); gv.push_back({36, 26}); gv.push_back({0, 26});
  hb.add(roller(gv, {231, 0, 0}, 80));
  B.moving("Crank pulley", "Steel outside, rubber in the middle. The rubber perishes with age and the outer ring can walk off, so check it runs true.", black, hb, Move::Crank);
  B.moving("Pulley bolt", "", steel, bolt(27, 14).on(aim({256, 0, 0}, {1, 0, 0})), Move::Crank);
}

void valvetrain(Builder& B) {
  const Soup spr = spring(12.5f, 1.9f, 40, 6), ret = lathe({{3.5f, 0}, {8, -2}, {10, 0}, {15, 0.5f}, {15, 3}, {8, 5}, {6, 7}, {3.5f, 7}}, 32);
  Soup caps, shafts;
  for (int b = 0; b < 2; b++) {
    const float sg = b ? -1.f : 1.f;
    Soup cam = axle(12, offX(b) - 160, kChainX + 8, 1, 28);
    for (float dx : {150.f, 53.f, -53.f, -150.f}) {
      cam.add(axle(15.5f, offX(b) + dx - 9, offX(b) + dx + 9));
      caps.add(box({offX(b) + dx, 322, 2}, {14, 46, 76}, 5), lean(b));
    }
    for (int c = b * 3; c < b * 3 + 3; c++) for (int k = 0; k < 3; k++) {
      const bool ex = k == 2; const float d = (ex ? 16 : -16) * D2R;
      float turn = sg * d + phi(b) + (float)((sim::kFireAt[c] + (ex ? sim::kExPeak : sim::kInPeak)) / 2) * D2R;
      cam.add(extrude(camLobe(ex, kBase, 1), 12, 0.6f).on(RX(turn) * facing(valveOf(c, k).seat.x + 6)));
    }
    B.moving("Camshaft", "One for each bank, turning at half the speed of the crank. It works all nine valves on its side.", journal, cam, Move::Cam, b, 24);
    Soup cs = gear(34, 48, 54, 7).on(facing(kChainX - 1.5f)); cs.add(gear(34, 48, 54, 7).on(facing(kChainX + 8.5f)));
    cs.add(axle(30, kChainX - 9, kChainX + 9)); for (int k = 0; k < 3; k++) cs.add(bolt(11, 7).on(RX(k * 120 * D2R) * aim({kChainX + 9, 18, 0}, {1, 0, 0})));
    B.moving("Cam sprocket", "", steel, cs, Move::Cam, b, 20);
    for (float z : {-25.f, 29.f}) shafts.add(axle(7, offX(b) - 158, offX(b) + 158, 1, 24).on(T(0, kPivY, z)), lean(b));
  }
  B.add("Camshaft bearing caps", "", satinAlloy, caps).inside = true; B.add("Rocker shafts", "", journal, shafts).inside = true;
  Soup ks = gear(17, 22.4f, 28, 7).on(facing(kChainX - 1.5f)); ks.add(gear(17, 22.4f, 28, 7).on(facing(kChainX + 8.5f)));
  B.moving("Crank sprocket", "", steel, ks, Move::Crank, 0, 20);
  // balance shaft, turned backwards by the outside of the chain
  Soup bs = axle(11, -166, kChainX + 7, 1, 28);
  Poly half; for (int k = 0; k <= 16; k++) half.push_back({17 * std::cos(kPiF * k / 16), 17 * std::sin(kPiF * k / 16)});
  bs.add(extrudeX(half, 112, 158, 1)); bs.add(extrudeX(half, -158, -112, 1).on(RX(kPiF)));
  for (float x : {90.f, -90.f}) bs.add(axle(17, x - 9, x + 9));
  B.moving("Balance shaft", "Lives in the middle of the V and spins backwards at crank speed. It cancels the rocking that a 90 degree V6 naturally has.", forged, bs, Move::Balance);
  Soup bg = gear(17, 22.4f, 28, 7).on(facing(kChainX - 1.5f)); bg.add(gear(17, 22.4f, 28, 7).on(facing(kChainX + 8.5f)));
  B.moving("Balance shaft sprocket", "Driven by the outside of the chain, which is why it turns the other way.", steel, bg, Move::Balance, 0, 20);
  const Vec2 cr{(kCamY + kCamZ) * r2, (kCamY - kCamZ) * r2};
  chainOn(B, loopPath({{{0, 0}, kCrankSp}, {cr, 2 * kCrankSp}, {{0, kBalY}, -kCrankSp}, {{-cr.x, cr.y}, 2 * kCrankSp}}, 36), 9.525f, 2, "A double-row chain drives both camshafts and the balance shaft. Unlike a belt, it isn't replaced on a schedule.");

  for (int c = 0; c < 6; c++) for (int k = 0; k < 3; k++) {
    Valve f = valveOf(c, k); const bool ex = k == 2; const int id = c * 3 + k, b = bank(c);
    Material vm = ex ? steel : journal; if (ex) vm.color = {0.50f, 0.43f, 0.37f};
    B.moving(ex ? "Exhaust valve" : "Intake valve", ex ? "41 mm across. One large exhaust valve sheds less heat than two small ones, which warms up the catalytic converter sooner." : "36 mm across, and there are two of them for each cylinder.", vm, makeValve(f.r, 3.4f, kTip).on(aim(f.seat, f.axis)).on(lean(b)), Move::Valve, id);
    B.moving("Valve spring", "", steel, spr, Move::Spring, id);
    B.moving("Spring retainer", "", zinc, ret.on(aim(f.seat + f.axis * 86, f.axis)).on(lean(b)), Move::Retainer, id);
    // rocker: roller on the cam at one end, the valve at the other, drawn from its pivot
    const float s = ex ? 1.f : -1.f;
    Soup rk = cyl(11, 14, 2, 28).on(aim({-7, 0, 0}, {1, 0, 0}));
    rk.add(tube({{0, 2, 0}, {0, 1, s * -20}}, 5.5f, 14)); rk.add(tube(smooth({{0, 2, 0}, {0, 0, s * 12}, {0, -7, s * 21}}, 6), 6, 14)); rk.add(cyl(7, 9, 1.5f, 20).on(T(0, -14, s * 21)));
    rk = rk.on(b ? RX(-45 * D2R) * S(1, 1, -1) : RX(45 * D2R));
    B.moving("Rocker arm", "Rides the cam on a small roller to cut friction. Oil pressure takes up the slack, so there are no valve gaps to set.", forged, rk, Move::Rocker, id);
    B.moving("Rocker roller", "", journal, axle(8, -5, 5, 0.8f, 28).on(T(0, -1, s * -20)).on(b ? RX(-45 * D2R) * S(1, 1, -1) : RX(45 * D2R)), Move::Rocker, id);
  }
}

void ignition(Builder& B) {
  Material cer{{0.82f, 0.81f, 0.78f}, 0, 0.12f, Plain, {0.9f, 0.9f, 0.9f}};
  Soup metal, white, boots, coils, tops, leads;
  for (int c = 0; c < 6; c++) {
    const int b = bank(c); const float x = cylX(c);
    Mat4 L = lean(b);
    coils.add(box({x, 374, 34}, {56, 24, 34}, 5, 3), L); tops.add(box({x, 387, 34}, {40, 4, 22}, 1.5f), L); coils.add(box({x, 372, 14}, {20, 14, 14}, 3), L);
    for (int k = 0; k < 2; k++) {
      Vec3 t = plugTip(c, k); const float sx = k ? -1.f : 1.f;
      metal.add(cyl(6, 34, 0.5f, 18).on(aim(t, plugDir)), L); metal.add(bolt(18, 12, true).on(aim(t + plugDir * 84, plugDir)), L);
      white.add(lathe({{0, 0}, {7, 0}, {7, 8}, {5.5f, 12}, {5, 26}, {0, 26}}, 20).on(aim(t + plugDir * 94, plugDir)), L);
      boots.add(lathe({{0, 0}, {10, 0}, {10.5f, 4}, {9.5f, 30}, {6, 38}, {0, 38}}, 20).on(aim(t + plugDir * 102, plugDir)), L);
      Vec3 e = t + plugDir * 138;
      leads.add(tube(smooth({e, e + plugDir * 14 + Vec3{0, 4, 0}, {x + sx * 24, 366, 78}, {x + sx * 18, 376, 60}, {x + sx * 16, 376, 48}}, 10), 4, 12), L);
    }
  }
  const char* pn = "Two in every cylinder, so a full set is twelve.";
  B.add("Spark plugs", pn, zinc, metal).shell = true; B.add("Spark plugs", pn, cer, white).shell = true; B.add("Plug boots", "", rubber, boots).shell = true;
  B.add("Plug leads", "Short leads from each coil to its two plugs.", rubber, leads).shell = true;
  B.add("Ignition coil", "One pack for each cylinder, with two coils inside. There is no distributor: the computer fires each plug itself.", plastic, coils).shell = true;
  B.add("Ignition coil", "", mag, tops).shell = true;
}

void intake(Builder& B) {
  const float py = 292;
  Soup man, flange, inj, rail;
  man.add(roller({{0, 0}, {30, 0}, {46, 10}, {48, 16}, {48, 300}, {46, 306}, {30, 316}, {0, 316}}, {-164, py, 0}, 56));
  for (float x : {-150.f, -90.f, -30.f, 30.f, 90.f, 136.f}) man.add(ringCyl(51, 47, 6, 1.5f, 56).on(aim({x, py, 0}, {1, 0, 0})));
  for (int c = 0; c < 6; c++) {
    const int b = bank(c); const float s = b ? -1.f : 1.f, x = cylX(c), xr = kPitch * (1 - c % 3) + s * 26.5f;
    Vec3 p0 = at(b, {x, 262, -80}), p1 = at(b, {x, 268, -98});
    man.add(tubeR(smooth({p0, p1, {lerp(x, xr, 0.7f), 292, s * 112}, {xr, 330, s * 96}, {xr, 360, s * 52}, {xr, 362, s * 4}, {xr, 338, s * -42}, {xr, 306, s * -56}, {xr, 286, s * -40}}, 9), [](float t) { return 23.5f - 2.5f * t; }, 26));
    flange.add(extrude(rrect(72, 48, 12), 12, 2).on(aim({x, 262, -79}, {0, 0, -1}) * RX(-kPiF / 2)), lean(b));
    Vec3 i0 = Vec3{lerp(x, xr, 0.5f), 284, s * 124}, d = norm(Vec3{0, 0.8f, s * 0.45f});
    inj.add(cyl(7, 34, 1.5f, 18).on(aim(i0, d))); inj.add(box(i0 + d * 22, {15, 13, 13}, 2.5f));
  }
  for (float s : {1.f, -1.f}) rail.add(tube({{136, 316, s * 142}, {-136, 316, s * 142}}, 8, 18));
  rail.add(tube(smooth({{134, 316, 142}, {162, 318, 128}, {168, 322, 60}, {168, 322, -60}, {162, 318, -128}, {134, 316, -142}}, 10), 6, 14));
  B.add("Intake manifold", "Magnesium. Flaps inside give each cylinder a long path at low revs for pulling power, and a short one at high revs.", mag, man); B.add("Intake manifold", "", alloy, flange);
  B.add("Fuel injectors", "One for each cylinder, spraying at the back of the intake valves.", plastic, inj); B.add("Fuel rail", "", alloyFine, rail);

  Soup tb = roller({{0, 0}, {40, 0}, {42, 3}, {42, 9}, {37, 12}, {37, 44}, {41, 46}, {41, 50}, {0, 50}}, {-214, py, 0}, 48);
  B.add("Throttle body", "There is no cable. A sensor on the pedal tells a small motor here how far to open.", alloy, tb);
  Soup mt = box({-190, py + 12, 52}, {40, 54, 34}, 6, 3); B.add("Throttle motor", "", plastic, mt);
  Soup el = tubeR(smooth({{-206, py, 0}, {-236, py + 6, 0}, {-258, py + 40, 0}, {-258, py + 92, 0}, {-236, py + 126, 0}, {-200, py + 130, 0}, {-166, py + 130, 0}}, 9), [](float t) { return t > 0.55f && t < 0.78f ? 42.f : 39.f; }, 32);
  B.add("Air flow sensor", "Sits in this pipe and measures the air going in. A dirty one makes these engines hesitate and use more fuel.", plastic, el);

  // air cleaner across the top, fed from both sides of the grille
  Soup box1 = extrude(roundCorners({{-172, -118}, {118, -150}, {150, -128}, {150, 128}, {118, 150}, {-172, 118}}, 24, 6), 50, 9, 3).on(T(0, 446, 0) * RX(kPiF / 2));
  Soup lid = extrude(roundCorners({{-158, -98}, {104, -128}, {130, -110}, {130, 110}, {104, 128}, {-158, 98}}, 20, 6), 10, 4, 3).on(T(0, 455, 0) * RX(kPiF / 2));
  B.add("Air cleaner", "There is a paper filter inside, behind each front duct.", plastic, box1); B.add("Air cleaner", "", plastic, lid);
  B.add("Air cleaner", "", alloyFine, flatText("V6", 74, {6, 455.6f, 0}, {0, 0, -1}, {-1, 0, 0}), 60);
  Soup duct, mouth, clips;
  for (float s : {1.f, -1.f}) {
    std::vector<Path> o;
    Path c = smooth({{138, 421, s * 92}, {186, 420, s * 96}, {240, 404, s * 112}, {290, 372, s * 132}, {330, 340, s * 146}}, 8);
    for (size_t k = 0; k < c.size(); k++) { float t = k / (float)(c.size() - 1), w = 42 + 16 * t, h = 19 - 1 * t; Path r; for (Vec2 v : roundCorners({{-w, -h}, {w, -h}, {w, h}, {-w, h}}, 15, 5)) r.push_back({c[k].x + v.y * 0.5f * t, c[k].y + v.y, c[k].z + v.x}); o.push_back(r); }
    duct.add(loft(o, true, false));
    Path r; for (Vec3 v : o.back()) r.push_back(v); mouth.add(loft({r, r}, false, true));
    for (float x : {60.f, -80.f}) clips.add(box({x, 436, s * (x > 0 ? 146.f : 129.f)}, {18, 22, 5}, 1.5f));
  }
  B.add("Air intake ducts", "One from each side behind the grille.", plastic, duct, 30); B.add("Air intake ducts", "", Material{{0.002f, 0.002f, 0.002f}, 0, 0.9f, Plain, {}}, mouth); B.add("Air cleaner clips", "", steel, clips);
}

void exhaust(Builder& B) {
  Soup man, fl, bolts;
  for (int c = 0; c < 6; c++) {
    const int b = bank(c); const float x = cylX(c); const Mat4 L = lean(b);
    fl.add(extrude(rrect(60, 50, 14), 9, 1.5f).on(T(x, 257, 79)), L);
    for (float d : {-1.f, 1.f}) bolts.add(bolt(12, 9).on(aim({x + d * 24, 257 + d * 14, 88}, {0, 0, 1})), L);
    man.add(tube(smooth({{x, 257, 86}, {x, 255, 104}, {x - 14, 243, 122}, {x - 40, 232, 128}, {x - 66, 230, 128}}, 8), 19.5f, 24), L);
  }
  for (int b = 0; b < 2; b++) {
    const float xf = cylX(b * 3) - 44;
    man.add(tubeR({{xf, 231, 128}, {xf - 90, 230, 128}, {-130, 229, 128}, {-176, 228, 128}}, [](float t) { return 21 + 7 * t; }, 26), lean(b));
  }
  // from here down it hangs straight, not leaned over
  Soup down, cat, pipe, box2, tail, hang, joint;
  for (float s : {1.f, -1.f}) {
    const Vec3 a{-172, (228 - 128) * r2, s * (228 + 128) * r2};
    man.add(tubeR(smooth({a, a + Vec3{-26, -4, 0}, a + Vec3{-44, -28, s * -2}, a + Vec3{-50, -58, s * -6}}, 8), [](float) { return 28.f; }, 26));
    joint.add(extrude(rrect(92, 74, 22), 10, 2).on(aim(a + Vec3{-50, -64, s * -6}, {0, 1, 0}) * RX(-kPiF / 2)));
    down.add(tubeR(smooth({a + Vec3{-50, -62, s * -6}, a + Vec3{-52, -86, s * -8}, a + Vec3{-66, -112, s * -14}, a + Vec3{-92, -128, s * -20}}, 8), [](float) { return 27.f; }, 26));
    const Vec3 c0 = a + Vec3{-88, -126, s * -19}, d = norm(Vec3{-1, -0.34f, s * -0.16f});
    cat.add(lathe({{0, 0}, {28, 0}, {54, 26}, {55, 30}, {55, 150}, {54, 154}, {28, 180}, {0, 180}}, 56).on(aim(c0, d)));
    const Vec3 e = c0 + d * 178;
    pipe.add(tube(smooth({e, e + d * 40, {-560, -122, s * 96}, {-640, -124, s * 62}, {-720, -124, s * 56}}, 10), 25, 26));
  }
  B.add("Exhaust manifold", "Thin steel, so it heats up quickly after a cold start.", extractor, man).hot = true;
  B.parts().back().shell = true;
  B.add("Exhaust manifold flanges", "", steel, fl).shell = true; B.add("Exhaust manifold nuts", "", zinc, bolts).shell = true; B.add("Exhaust joint", "", steel, joint).shell = true;
  Material alz = zinc; alz.color = {0.55f, 0.55f, 0.56f}; alz.rough = 0.45f;
  auto off = [&](const char* n, const char* note, Material m, const Soup& s) -> Part& { Part& q = B.add(n, note, m, s); q.muffler = true; return q; };
  off("Front pipe", "", extractor, down);
  off("Catalytic converter", "One for each bank. Switch to open pipes to take these and the mufflers off.", alz, cat);
  off("Exhaust pipe", "", extractor, pipe);
  Poly ov = roundCorners({{-190, -66}, {190, -66}, {190, 66}, {-190, 66}}, 50, 12);
  box2.add(extrude(ov, 330, 14, 4).on(facing(-712) * T(0, -124, 0))); for (float x : {-740.f, -1010.f}) box2.add(extrude(inset(ov, -2), 8, 2.5f).on(facing(x) * T(0, -124, 0)));
  off("Muffler", "One big box at the back quietens both sides.", alz, box2);
  for (float z : {-34.f, 34.f}) for (float r : {24.f, 22.f}) { Soup t = tube(smooth({{-1036, -124, z}, {-1090, -122, z}, {-1140, -128, z}, {-1190, -140, z}}, 9), r, 28, false); tail.add(r > 23 ? t : t.flip()); }
  off("Tailpipes", "", chrome, tail);
  for (float x : {-770.f, -990.f}) { hang.add(box({x, -376, 0}, {26, 340, 26}, 3)); hang.add(box({x, -200, 0}, {30, 14, 260}, 4)); hang.add(box({x, kFloorY + 6, 0}, {60, 12, 300}, 3)); }
  off("Exhaust stand", "", black, hang).stand = true;
}

void front(Builder& B) {
  // timing cover: covers the chain up to both camshafts, with a dip for the middle of the V
  Poly h = {{0, -62}, {84, -62}, {112, 14}, {272, 158}, {288, 214}, {262, 268}, {206, 284}, {148, 246}, {58, 172}, {0, 172}}, tc = h;
  for (int k = (int)h.size() - 2; k > 0; k--) tc.push_back({-h[k].x, h[k].y});
  tc = roundCorners(tc, 24, 6);
  Soup t = extrude(tc, 34, 7, 3).on(facing(214)).orient(), n = extrude(inset(tc, 4), 30, 5, 2).on(facing(210)).orient().flip(), whole;
  for (int k = 0; k < 4; k++) for (float s : {1.f, -1.f}) t.add(box({0, 0, 0}, {13, 78, 9}, 3.5f).on(T(212, 72 + k * 42.f, s * (78 + k * 45.f)) * RX(s * 45 * D2R)));
  whole = t; whole.add(n);
  Part& p = B.add("Timing cover", "Alloy. The chain, its tensioner and the balance shaft drive are all behind it.", alloy, t); p.shell = p.hasSolid = true; p.solid = bake(whole);
  Soup tb; { Poly l = inset(tc, 9); for (size_t k = 0; k < l.size(); k += 7) tb.add(bolt(10, 6), aim({213, l[k].y, l[k].x}, {1, 0, 0})); }
  B.add("Timing cover bolts", "", zinc, tb).shell = true;

  Soup wp = roller({{0, 0}, {58, 0}, {60, 4}, {58, 14}, {30, 18}, {24, 26}, {0, 26}}, {211, waterP.y, waterP.z}); wp.add(tubeR(smooth({{222, 178, 66}, {224, 206, 96}, {232, 226, 130}, {252, 238, 158}}, 8), [](float) { return 20.f; }, 24));
  B.add("Water pump", "", alloy, wp);
  B.add("Radiator hose", "", rubber, tubeR(smooth({{246, 236, 152}, {280, 246, 176}, {322, 236, 196}, {356, 206, 204}}, 10), [](float) { return 23.f; }, 26, false));
  Soup th = box({188, 224, 24}, {44, 54, 62}, 9, 3); th.add(tubeR(smooth({{204, 236, 24}, {226, 262, 22}, {262, 276, 14}, {286, 276, 8}}, 8), [](float) { return 20.f; }, 24));
  B.add("Thermostat housing", "The computer can open this thermostat early when the engine is working hard.", plastic, th);
  B.add("Radiator hose", "", rubber, tubeR(smooth({{278, 276, 9}, {312, 272, -6}, {346, 246, -30}, {366, 206, -48}}, 10), [](float) { return 22.f; }, 26, false));

  // oil filter: a paper cartridge in an upright housing
  Soup of = lathe({{0, 0}, {26, 0}, {29, 4}, {29, 96}, {0, 96}}, 44).on(T(182, 214, -142));
  of.add(box({182, 214, -120}, {52, 40, 70}, 8, 3));
  Soup cap = lathe({{0, 0}, {33, 0}, {33, 22}, {30, 30}, {14, 33}, {0, 33}}, 44).on(T(182, 310, -142)); for (int k = 0; k < 18; k++) cap.add(box({32.6f, 12, 0}, {3, 20, 5}, 1).on(RY(k * 20 * D2R)).on(T(182, 310, -142)));
  B.add("Oil filter housing", "Upright, so the oil drains back and you can change the filter from above without a mess.", alloy, of);
  B.add("Oil filter cap", "The paper filter lifts out with this cap. Fit the new rubber ring that comes with it.", plastic, cap);

  // things the belt drives
  AltSet a = makeAlternator({kBeltX - 65, altP.y, altP.z});
  a.body.add(box({186, 12, 150}, {60, 26, 80}, 7)); a.body.add(box({186, -48, 158}, {60, 24, 90}, 7));
  B.add("Alternator", "", alloy, a.body).shell = true; B.add("Alternator", "", forged, a.band).shell = true;
  { Soup pl = a.pulley.on(S(1, 0.76f, 0.76f)); Part& q = B.add("Alternator pulley", "", zinc, pl); q.move = Move::Alternator; q.shell = q.noCap = true; }
  Soup ac = roller({{0, 0}, {40, 0}, {52, 8}, {54, 16}, {54, 128}, {50, 140}, {0, 144}}, {90, acP.y, acP.z});
  for (int k = 0; k < 6; k++) ac.add(box({160, 0, 0}, {120, 7, 10}, 2.5f).on(T(0, acP.y, acP.z) * RX(k * 60 * D2R) * T(0, 54, 0))); ac.add(box({150, -12, -140}, {80, 60, 50}, 7));
  B.add("Air conditioning compressor", "", castAlloy, ac);
  Soup ps = roller({{0, 0}, {30, 0}, {36, 6}, {38, 40}, {30, 48}, {16, 52}, {0, 52}}, {186, steerP.y, steerP.z}); ps.add(box({186, steerP.y - 44, steerP.z}, {34, 56, 44}, 6));
  B.add("Power steering pump", "", castAlloy, ps);
  Soup rsv = lathe({{0, 0}, {30, 0}, {34, 6}, {34, 52}, {30, 58}, {0, 60}}, 40).on(T(196, 292, -72)); rsv.add(lathe({{0, 0}, {20, 0}, {20, 12}, {0, 14}}, 32).on(T(196, 350, -72)));
  B.add("Power steering reservoir", "", plastic, rsv);
  auto pulley = [&](const Wheel& w, float hub) {
    const float r = std::fabs(w.r);
    Poly q = {{0, 0}, {hub, 0}, {hub, 6}, {r - 10, 6}, {r - 7, 0}, {r - 1, 0}};
    if (w.r > 0) for (int k = 0; k < 6; k++) { q.push_back({r + 0.5f, 2 + k * 4.4f}); q.push_back({r - 2.2f, 4.2f + k * 4.4f}); }
    q.push_back({r, 28}); q.push_back({r - 7, 28}); q.push_back({r - 10, 16}); q.push_back({hub, 14}); q.push_back({hub - 3, 20}); q.push_back({0, 20});
    return roller(q, {kBeltX - 14, 0, 0}, 72);
  };
  auto turning = [&](const char* n, const Wheel& w, int idx) { Soup s = pulley(w, 20); for (int k = 0; k < 4; k++) s.add(bolt(9, 5).on(RX(k * 90 * D2R) * aim({kBeltX, 12, 0}, {1, 0, 0}))); Part& q = B.add(n, "", idx == 3 ? plastic : black, s); q.move = Move::Accessory; q.idx = idx; };
  turning("Water pump pulley", waterP, 0); turning("Power steering pulley", steerP, 1); turning("Compressor pulley", acP, 2); turning("Belt tensioner", idler, 3);
  Soup arm = box({224, idler.y - 26, idler.z - 14}, {16, 78, 26}, 6); arm.add(axle(26, 210, 230).on(T(0, idler.y - 56, idler.z - 26)));
  B.add("Belt tensioner", "A spring keeps the belt tight, so there is nothing to adjust.", castAlloy, arm);
  std::vector<Pulley> run; for (const Wheel& w : {crankP, altP, idler, waterP, steerP, acP}) run.push_back({{w.z, w.y}, w.r});
  B.add("Drive belt", "One long ribbed belt drives everything on the front. Draw its path before you take it off.", rubber, beltSoup(loopPath(run, 24), kBeltX, 12, 2.5f, 2));
}

void underneath(Builder& B) {
  Poly up = roundCorners({{180, -64}, {180, -112}, {30, -118}, {-180, -118}, {-180, -64}}, 9, 4), lo = roundCorners({{46, -112}, {22, -190}, {-164, -190}, {-176, -112}}, 16, 6);
  auto mid = [](const Soup& e, float w) { return e.on(T(0, 0, -w / 2)); };
  auto noTop = [](const Soup& q, float y) { return without(q, [y](Vec3 a, Vec3 b, Vec3 c) { return a.y > y && b.y > y && c.y > y; }); };
  // upper half is cast, lower half is a pressed pan
  Soup u = mid(extrude(up, 214, 6, 2), 214), ui = mid(extrude({{175, -58}, {175, -112}, {38, -113}, {38, -126}, {-170, -126}, {-170, -112}, {-175, -106}, {-175, -58}}, 202), 202).orient().flip(), us = u, uv;
  uv = without(noTop(u, -64.6f), [](Vec3 a, Vec3 b, Vec3 c) { return a.y < -117.5f && b.y < -117.5f && c.y < -117.5f; });
  Soup rib; for (float x : {140.f, 90.f, 0.f, -60.f, -120.f}) for (float z : {108.f, -108.f}) rib.add(box({x, -90, z}, {8, 44, 7}, 2)); for (float z : {112.f, -112.f}) rib.add(box({0, -66, z}, {360, 8, 16}, 2));
  uv.add(rib); us.add(ui); us.add(rib);
  uv.add(without(ui, [](Vec3 a, Vec3 b, Vec3 c) { return (a.y > -58.1f && b.y > -58.1f && c.y > -58.1f) || (a.y < -125.9f && b.y < -125.9f && c.y < -125.9f); }));
  Part& p = B.add("Upper sump", "Cast alloy, and part of what keeps the bottom of the engine stiff.", castAlloy, uv); p.shell = p.hasSolid = true; p.solid = bake(us);
  Soup l = mid(extrude(lo, 190, 9, 3), 190), li = mid(extrude(inset(lo, 2.5f), 185, 7, 3), 185).orient().flip(), ls = l; ls.add(li);
  Part& q = B.add("Sump", "Holds about 7.5 litres of 5W-30. It is shown empty because the engine rolls over on its stand here.", black, noTop(l, -112.6f)); q.shell = q.hasSolid = true; q.solid = bake(ls);
  Part& qi = B.add("Sump", "", bareIron, noTop(li, -115.f)); qi.shell = qi.noCap = true;
  Soup sb; for (int k = 0; k < 6; k++) for (float z : {-113.f, 113.f}) sb.add(bolt(10, 6), aim({150 - k * 60.f, -70, z}, {0, -1, 0})); sb.add(bolt(19, 11), aim({-80, -170, 94}, {0, -0.1f, 1}));
  B.add("Sump bolts and drain plug", "", zinc, sb).shell = true;
  Soup pick = tube(smooth({{120, -50, -40}, {60, -84, -30}, {-10, -130, -10}, {-64, -166, 0}}, 8), 9, 16); pick.add(lathe({{0, 0}, {32, 0}, {36, 5}, {32, 12}, {8, 18}, {0, 18}}, 32).on(T(-66, -182, 0)));
  B.add("Oil pickup", "", forged, pick);
  Soup st = lathe({{0, 0}, {28, 0}, {36, 6}, {36, 112}, {32, 118}, {28, 130}, {0, 130}}, 40).on(aim({-46, -44, 152}, {-1, 0, 0})); st.add(cyl(19, 74, 4, 32).on(aim({-70, -4, 160}, {-1, 0, 0})));
  B.add("Starter motor", "", black, st).shell = true;

  // workshop stand: the engine bolts to a head that turns, so it can roll over
  Soup turn, sd, cas;
  for (int k = 0; k < 4; k++) { float a = (45 + k * 90) * D2R; Vec3 f{-192, 170 * std::sin(a), 170 * std::cos(a)}, h{-318, 62 * std::sin(a), 62 * std::cos(a)}; turn.add(steelBeam(f, f + Vec3{-34, 0, 0}, 24)); turn.add(steelBeam(f + Vec3{-30, 0, 0}, h, 22)); turn.add(bolt(17, 10).on(aim(f + Vec3{-36, 0, 0}, {-1, 0, 0}))); }
  turn.add(axle(88, -334, -318, 3, 48)); turn.add(axle(33, -470, -330, 2, 40));
  B.add("Turning head", "The engine rolls over on this for the cutaway view, just like a real workshop stand.", red, turn);
  sd.add(axle(44, -462, -352, 2, 40)); sd.add(steelBeam({-408, -486, 0}, {-408, -30, 0}, 62)); sd.add(steelBeam({-396, -290, 0}, {-210, -486, 0}, 34));
  sd.add(steelBeam({-450, -486, 0}, {290, -486, 0}, 46)); sd.add(steelBeam({-408, -486, -270}, {-408, -486, 270}, 46)); sd.add(steelBeam({270, -486, -150}, {270, -486, 150}, 46));
  for (Vec2 v : {Vec2{-408, -250}, Vec2{-408, 250}, Vec2{270, -130}, Vec2{270, 130}}) { cas.add(castor({v.x, kFloorY + 30, v.y})); sd.add(castorFork(v.x, v.y)); }
  B.add("Engine stand", "", red, sd).stand = true; B.add("Castors", "", rubber, cas).stand = true;
}
}  // namespace

Model buildModel() {
  Builder B;
  B.m.parts.reserve(500);
  block(B); heads(B); covers(B); bottomEnd(B); valvetrain(B); ignition(B); intake(B); exhaust(B); front(B); underneath(B);
  std::vector<std::vector<Vec3>> sp;
  for (int c = 0; c < 6; c++) sp.push_back({at(bank(c), plugTip(c, 0) - plugDir * 3), at(bank(c), plugTip(c, 1) - plugDir * 3)});
  gasAndSpark(B, R, sp);
  room(B, {0.30f, 0.36f, 0.42f});
  return std::move(B.m);
}

Mat4 partTransform(const Part& p, double th, float, const Model& M) {
  const float t = (float)(th * kPiF / 180);
  const int c = p.idx / 3, k = p.idx % 3, b = bank(c);
  auto lift = [&] { return (float)sim::valveLift(th - sim::kFireAt[c], k != 2) * 1000; };
  switch (p.move) {
    case Move::Crank: return mm(RX(-t));
    case Move::Cam: { Vec3 q = at(p.idx, {0, kCamY, kCamZ}); return mm(T(q) * RX(-t / 2)); }
    case Move::Balance: return mm(T(0, kBalY, 0) * RX(t));
    case Move::Piston: case Move::Rod: {
      float a = (float)((th - sim::kFireAt[p.idx]) * kPiF / 180);
      Mat4 m = RX(phi(bank(p.idx))) * T(cylX(p.idx), kDeck - 0.6f - kCrown - (float)sim::pistonFromTdc(a) * 1000, 0);
      if (p.move == Move::Rod) m = m * RX(std::asin(kThrow * std::sin(a) / kRodL));
      return mm(m);
    }
    case Move::Valve: case Move::Retainer: return mm(T(mulD(lean(b), valveOf(c, k).axis) * -lift()));
    case Move::Spring: {
      Valve f = valveOf(c, k); float s = 1 - lift() / 40;
      return mm(aim(at(b, f.seat), mulD(lean(b), f.axis)) * T(0, 46 + 40 * (1 - s) - 40 * (1 - s), 0) * S(1, s, 1));
    }
    case Move::Rocker: {
      Vec3 q = at(b, {valveOf(c, k).seat.x, kPivY, k == 2 ? 29.f : -25.f});
      float a = std::atan(lift() / 21) * (k == 2 ? 1.f : -1.f) * (b ? -1.f : 1.f);
      return mm(T(q) * RX(a));
    }
    case Move::Chain: return chainAt(M, p.idx, th, kCrankSp, kChainX);
    case Move::Alternator: return mm(T(kBeltX - 65, altP.y, altP.z) * RX(-t * crankP.r / altP.r));
    case Move::Accessory: { const Wheel w[4] = {waterP, steerP, acP, idler}; const Wheel& q = w[p.idx]; return mm(T(0, q.y, q.z) * RX(-t * crankP.r / q.r)); }
    case Move::Gas: {
      float a = (float)((th - sim::kFireAt[p.idx]) * kPiF / 180), y = kDeck - 0.4f - (float)sim::pistonFromTdc(a) * 1000;
      return mm(RX(phi(bank(p.idx))) * T(cylX(p.idx), y, 0) * S(1, std::max(3.f, kDeck + 4 - y), 1));
    }
    default: return Mat4{};
  }
}
#endif
