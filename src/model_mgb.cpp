// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// 1973 MGB GT: the 1.8 litre B-series, 18V version. Plugs on the right (+Z), carburettors and camshaft on the left (-Z).
// Bore, stroke, rod length, valve sizes and timing are the real figures; the castings' exact shapes are estimated.
#ifdef ENGINE_MGB
#include "kit.hpp"
using namespace kit;

namespace {
const float R = 40.13f, kDeck = 253, kThrow = 44.45f, kRodL = 165.1f, kCrown = 42.85f, X0 = -192, X1 = 192, kRoof = 100;
const float cx[4] = {137, 49, -49, -137};                    // 1-2 and 3-4 sit closer together than 2-3
const float mains[5] = {181, 93, 0, -93, -181};
const float kCamY = 112, kCamZ = -70, kRatio = 1.426f, kCrankSp = 33.35f, kChainX = 209;
const float kSeat = kDeck + 12, kVz = 2, kTip = 102, kPivY = kSeat + kTip + 5, kPivZ = -31, kArm = 33;
const float kPortZ = -77, kBeltX = 262;
const Vec2 pump{12, 200}, alt{160, 165};                     // (z, y)
Material enamel{{0.0155f, 0.0155f, 0.0165f}, 0, 0.25f, CastPaint, {0.60f, 0.60f, 0.61f}};
Material satin{{0.020f, 0.020f, 0.021f}, 0, 0.30f, Plain, {0.05f, 0.05f, 0.05f}};
Material rusty{{0.28f, 0.225f, 0.19f}, 1, 0.62f, CastAlloy, {0.6f, 0.6f, 0.6f}};

// Along the engine the valves go exhaust, intake, intake, exhaust, and the same again.
float side(int c) { return c % 2 == 0 ? 1.f : -1.f; }
float valveX(int c, bool ex) { return cx[c] + side(c) * (ex ? 22.5f : -18.5f); }
float valveR(bool ex) { return ex ? 17.05f : 20.65f; }
std::vector<float> bores() { return {cx, cx + 4}; }

void block(Builder& B) {
  Poly outer = {{-112, -50}, {-92, -50}, {-90, 34}, {-90, 132}, {-52, 132}, {-48, kRoof}, {60, kRoof}, {82, 34}, {92, -50}, {112, -50}, {112, -40}, {100, -34}, {100, 40}, {92, 66},
                {74, 90}, {66, 112}, {66, 236}, {70, 241}, {70, kDeck}, {-78, kDeck}, {-78, 243}, {-84, 236}, {-94, 226}, {-94, 104}, {-104, 60}, {-104, -34}, {-112, -40}};
  Soup s, in, bore, all = skin(outer, X0, X1, {kDeck, kRoof});
  for (size_t i = 0; i < all.p.size(); i += 3) {
    Vec3 a = all.p[i], b = all.p[i + 1], c = all.p[i + 2];
    bool end = std::fabs(a.x - b.x) < 0.1f && std::fabs(b.x - c.x) < 0.1f;
    auto inC = [&](Vec3 v) { return v.z > -92.1f && v.z < 92.1f && v.y < (v.z > -47 ? kRoof + 0.1f : 132.1f) && !(v.z > 92.05f); };
    (!end && inC(a) && inC(b) && inC(c) ? in : s).tri(a, b, c);
  }
  s.add(holedPlate(X0, X1, -78, 70, kDeck, bores(), R, 56));
  in.add(holedPlate(X0, X1, -48, 60, kRoof, bores(), R, 56).flip());
  for (float x : cx) bore.add(lathe({{R, kRoof}, {R, kDeck}}, 56).flip(), T(x, 0, 0));
  // five main bearing webs
  Poly web = {{-91, -48}, {-89, 34}, {-50, 60}, {-48, kRoof + 1}, {60, kRoof + 1}, {82, 34}, {91, -48}, {60, -48}, {48, -2}, {28, -2}};
  for (int k = 1; k < 12; k++) web.push_back({28 * std::cos(k * kPiF / 12), -2 + 28 * std::sin(k * kPiF / 12)});
  for (Vec2 v : {Vec2{-28, -2}, Vec2{-48, -2}, Vec2{-60, -48}}) web.push_back(v);
  for (float x : mains) in.add(extrudeX(web, x - 11, x + 11));
  // ribs and bosses
  s.add(box({0, 122, 68}, {376, 18, 16}, 5));                              // main oil gallery along the right side
  s.add(box({0, 60, -104}, {380, 9, 14}, 3)); s.add(box({0, 246, 70}, {380, 9, 8}, 2.5f));
  for (float x : mains) { s.add(box({x * 0.98f, 180, 66}, {12, 108, 9}, 4)); s.add(box({x * 0.98f, 4, 101}, {14, 72, 10}, 4)); s.add(box({x * 0.98f, 8, -104}, {14, 78, 10}, 4)); }
  for (float x : cx) s.add(box({x, 190, 62}, {66, 92, 14}, 6.5f, 4));
  s.add(cyl(25, 22, 4).on(aim({-40, 100, 66}, {0, 0.64f, 0.77f}))); s.add(box({-40, 96, 72}, {62, 48, 30}, 9));   // distributor boss
  s.add(box({62, 62, 92}, {78, 54, 34}, 8));                               // filter pad
  for (float z : {-108.f, 108.f}) s.add(box({120, -4, z}, {84, 58, 16}, 6));
  Part& p = B.add("Cylinder block", "Cast iron, 3.16 in bore and 3.5 in stroke, which makes 1,798 cc. Black is right for a 1973 engine: MG changed from maroon in August 1971.", enamel, s);
  p.shell = true; p.hasSolid = true;
  { Soup whole = s; whole.add(in); whole.add(bore); p.solid = bake(whole); }
  Part& pi = B.add("Crankcase", "", bareIron, in); pi.shell = pi.noCap = true;
  Part& pb = B.add("Cylinder bore", "80.26 mm across. The bores in each pair sit so close that there is no water between them.", honed, bore); pb.shell = pb.noCap = true;

  Soup plugs, caps, bolts;
  for (float x : {137.f, 47.f, -137.f}) plugs.add(lathe({{0, 1}, {14, 1}, {16, 5}, {19, 5}, {20, -4}}, 28), aim({x, 152, 70}, {0, 0, 1}));
  B.add("Core plugs", "Pressed steel plugs that seal the holes left from casting the water jacket. A weeping one is a common leak.", zinc, plugs).shell = true;
  Poly cp;
  for (int k = 0; k <= 12; k++) cp.push_back({28 * std::cos(kPiF + k * kPiF / 12), -2 + 28 * std::sin(kPiF + k * kPiF / 12)});
  for (Vec2 v : {Vec2{54, -2}, Vec2{54, -26}, Vec2{36, -47}, Vec2{-36, -47}, Vec2{-54, -26}, Vec2{-54, -2}}) cp.push_back(v);
  for (float x : mains) {
    caps.add(extrudeX(cp, x - 10, x + 10, 1.2f));
    for (float z : {-41.f, 41.f}) bolts.add(bolt(15, 10), aim({x, -30, z}, {0, -1, 0}));
  }
  B.add("Main bearing caps", "Five of them. The first MGBs, before late 1964, only had three.", forged, caps).inside = true;
  B.add("Main cap nuts", "", steel, bolts).inside = true;

  Soup covers, cb;
  for (float x : {93.f, -93.f}) {
    covers.add(extrude(rrect(150, 82, 14), 9, 3, 3).on(aim({x, 180, -94}, {0, 0, -1}) * RX(-kPiF / 2)));
    covers.add(extrude(rrect(112, 48, 12), 7, 3, 3).on(aim({x, 180, -101}, {0, 0, -1}) * RX(-kPiF / 2)));
    cb.add(bolt(14, 8), aim({x, 180, -107}, {0, 0, -1}));
  }
  B.add("Tappet chest covers", "Two pressed covers on the carburettor side, with the tappets and pushrods behind them. Their cork gaskets are a well-known oil leak.", enamel, covers).shell = true;
  B.add("Cover bolts", "", zinc, cb).shell = true;
  B.add("Engine number plate", "Riveted to the right side of the block. A 1973 engine starts with 18V.", alloyFine, box({96, 224, 70}, {70, 20, 2.4f}, 0.8f)).shell = true;
}

// The heart-shaped chamber: distance from the bore's centre to its wall at angle a.
float chamber(float a) {
  float s = std::sin(a), lim = (s > 0 ? 27.f : 23.f) / std::max(0.02f, std::fabs(s));
  float r = std::pow(std::pow(38.8f, -5.f) + std::pow(lim, -5.f), -0.2f);
  float d = std::remainder(a + kPiF / 2, 2 * kPiF);
  return r - 8 * std::exp(-d * d / 0.09f);
}
Path chamberRing(int c, float y, float k = 1) {
  Path p;
  for (int i = 0; i < 72; i++) { float a = 2 * kPiF * i / 72, r = chamber(a) * k; p.push_back({cx[c] + side(c) * r * std::cos(a), y, kVz * 0.5f + r * std::sin(a)}); }
  return p;
}
Path portPath(int c, bool ex) {
  float x = valveX(c, ex), m = ex ? (c == 0 ? 166.f : c == 3 ? -166.f : 0.f) : (c < 2 ? 93.f : -93.f);
  return smooth({{x, kSeat, kVz}, {x, kSeat + 15, kVz - 1}, {lerp(x, m, 0.18f), kSeat + 25, -16}, {lerp(x, m, 0.75f), kSeat + 26, -44}, {m, kSeat + 25, -62}, {m, kSeat + 25, kPortZ - 1}}, 8);
}

void head(Builder& B) {
  const float top = 333;
  Poly o = {{-76, kDeck}, {66, kDeck}, {68, 257}, {68, 270}, {62, 282}, {58, 300}, {62, 322}, {66, 326}, {66, top}, {-68, top}, {-76, 326}};
  Soup s = skin(o, X0, X1, {kDeck}), solid = extrudeX(o, X0, X1), in;
  s.add(holedPlate(X0, X1, -76, 66, kDeck, bores(), R, 72).flip());
  for (int c = 0; c < 4; c++) {
    // flat squish area between bore and chamber, then the chamber's wall and roof
    Path rim, lo = chamberRing(c, kDeck), hi = chamberRing(c, kSeat, 0.985f);
    for (int i = 0; i < 72; i++) { float a = 2 * kPiF * i / 72; rim.push_back({cx[c] + side(c) * R * std::cos(a), kDeck, R * std::sin(a)}); }
    in.add(loft({rim, lo, hi}, false, false));
    std::vector<Path> roof;
    for (int k = 0; k <= 16; k++) roof.push_back(chamberRing(c, kSeat, 0.985f * (1 - k / 16.f) + 0.001f));
    in.add(without(loft(roof, false, false), [&](Vec3 a, Vec3 b, Vec3 d) {
      Vec3 m = (a + b + d) * (1 / 3.f);
      for (bool ex : {false, true}) if (std::hypot(m.x - valveX(c, ex), m.z - kVz) < valveR(ex) - 2.2f) return true;
      return false; }));
    solid.add(loft({lo, hi}, true, true).orient().flip());
    for (bool ex : {false, true}) {
      float r = ex ? 14.6f : 18.2f;
      Path pp = portPath(c, ex);
      in.add(tube(pp, r, 28, false).flip());
      solid.add(tube(pp, r, 28, true).orient().flip());
    }
  }
  Soup deco;
  for (float x : {166.f, 93.f, 0.f, -93.f, -166.f}) deco.add(box({x, kSeat + 25, -72}, {std::fabs(x) == 93 ? 56.f : 48.f, 50, 12}, 5));
  for (int c = 0; c < 4; c++) deco.add(cyl(17, 17, 4).on(aim({cx[c] + side(c) * 3, 283, 52}, {0, 0.5f, 0.866f})));
  for (float x : {181.f, 93.f, 0.f, -93.f, -181.f}) deco.add(cyl(11, 76, 2, 24).on(T(x * 0.985f, 256, 60)));
  deco.add(box({216, 306, -4}, {60, 54, 78}, 10, 3));                      // nose that carries the thermostat
  s.add(deco); solid.add(deco);
  Part& p = B.add("Cylinder head", "Cast iron, designed with Harry Weslake. All the ports are on the carburettor side, and there are only five of them: some cylinders share.", enamel, s);
  p.shell = true; p.solid = bake(solid); p.hasSolid = true;
  Part& pc = B.add("Combustion chamber", "Heart-shaped, with a point between the valves that swirls the mixture past the plug. This one is the 9 to 1 version.", bareIron, in); pc.shell = pc.noCap = true;
  Soup seats, guides, nuts;
  for (int c = 0; c < 4; c++) for (bool ex : {false, true}) {
    seats.add(ringCyl(valveR(ex) + 1.4f, valveR(ex) - 3.2f, 5, 1, 40), T(valveX(c, ex), kSeat - 0.5f, kVz));
    guides.add(ringCyl(8, 4.5f, 46, 1, 20), T(valveX(c, ex), kSeat + 31, kVz));
  }
  B.add("Valve seats", "Soft iron from before unleaded petrol. Unless the head has been fitted with hardened seats, use a valve-saver additive.", steel, seats).inside = true;
  B.add("Valve guides", "Worn guides are why an old MGB puffs blue smoke when you start off again after idling.", bareIron, guides).inside = true;
  for (float x : {181.f, 93.f, 0.f, -93.f, -181.f}) nuts.add(bolt(16, 12), T(x * 0.985f, top - 1, 57));
  B.add("Head nuts", "Slacken and tighten these a little at a time, working out from the middle.", zinc, nuts).shell = true;
}

void coverAndFront(Builder& B) {
  // pressed steel rocker cover, held by two long nuts
  const Poly out = roundCorners({{-74, 334}, {-74, 338}, {-65, 341}, {-62, 390}, {-52, 410}, {-32, 419}, {12, 419}, {30, 409}, {39, 390}, {42, 341}, {51, 338}, {51, 334}}, 5, 4);
  auto ring = [&](float x, float gap) {
    float end = 13 * smoothstepf(160, 184, std::fabs(x));
    Path r;
    for (Vec2 v : out) {
      float up = clampf((v.y - 341) / 30, 0, 1), top = clampf((v.y - 392) / 22, 0, 1), sd = v.x > -11 ? 1.f : -1.f;
      r.push_back({x, v.y - (end * 0.9f + gap) * top, v.x - sd * (end * 0.8f * up + gap)});
    }
    return r;
  };
  std::vector<Path> o, i;
  for (int k = 0; k <= 92; k++) { float x = -184 + k * 4.f; o.push_back(ring(x, 0)); i.push_back(ring(clampf(x, -182, 182), 1.8f)); }
  Soup s = loft(o, true, true), in = loft(i, true, true).orient().flip(), solid = s;
  solid.add(in);
  Part& p = B.add("Rocker cover", "Pressed steel on a cork gasket. The two nuts only need to be snug: overtightening bends the cover and makes it leak.", enamel, s, 50); p.shell = true; p.solid = bake(solid); p.hasSolid = true;
  Soup nut, cup;
  for (float x : {92.f, -92.f}) { nut.add(lathe({{0, 0}, {8, 0}, {8, 26}, {6, 30}, {0, 31}}, 6).on(T(x, 422, -11))); cup.add(lathe({{0, 0}, {17, 0}, {17, 2}, {10, 5}, {0, 5}}, 32).on(T(x, 418, -11))); }
  B.add("Rocker cover nuts", "", chrome, nut).shell = true; B.add("Rocker cover nuts", "", zinc, cup).shell = true;
  Soup cap = lathe({{0, 0}, {19, 0}, {19, 8}, {29, 9}, {31, 12}, {31, 26}, {27, 31}, {0, 33}}, 40);
  for (int k = 0; k < 12; k++) cap.add(box({30, 18, 0}, {4, 13, 6}, 1.5f).on(RY(k * 30 * D2R)));
  B.add("Oil filler cap", "Six pints of oil on a late engine like this, or seven and a quarter with an oil cooler. The cap is also a filter, so it needs replacing now and then.", black, cap.on(T(142, 414, -11))).shell = true;

  // timing cover: a pressed shell round both sprockets
  Poly tc;
  for (auto& q : loopPath({{{0, 0}, 46}, {{kCamZ, kCamY}, 79}}, 26)) tc.push_back(q.p);
  Soup t = extrude(tc, 34, 9, 3).on(facing(233)).orient(), tin = extrude(inset(tc, 2.5f), 30, 7, 2).on(facing(230.5f)).orient().flip();
  Soup lip; { Poly l = inset(tc, -9); lip = extrude(l, 3, 0.6f).on(facing(201)); }
  Soup vis = t; vis.add(lip);
  Part& tp = B.add("Timing cover", "Pressed steel. It hides the chain that turns the camshaft at half crank speed.", enamel, vis); tp.shell = tp.hasSolid = true;
  { Soup whole = vis; whole.add(tin); tp.solid = bake(whole); }
  Soup tb;
  { Poly l = inset(tc, -5); for (size_t k = 0; k < l.size(); k += 6) tb.add(bolt(9, 5), aim({201, l[k].y, l[k].x}, {1, 0, 0})); }
  B.add("Timing cover bolts", "", zinc, tb).shell = true;
  Poly fp = roundCorners({{-116, -48}, {116, -48}, {116, 40}, {80, 96}, {68, 250}, {-80, 250}, {-150, 190}, {-150, 90}, {-116, 30}}, 14, 4);
  B.add("Engine front plate", "The engine mounts bolt to this steel plate.", enamel, extrude(fp, 5, 0.8f).on(facing(198))).shell = true;

  Soup wp;
  wp.add(extrude(roundCorners({{pump.x - 42, 150}, {pump.x + 42, 150}, {pump.x + 48, 200}, {pump.x + 34, 244}, {pump.x - 34, 244}, {pump.x - 48, 200}}, 20, 5), 26, 6).on(facing(224)).orient());
  wp.add(roller({{0, 0}, {34, 0}, {30, 14}, {20, 22}, {18, 34}, {0, 34}}, {222, pump.y, pump.x}));
  wp.add(tubeR(smooth({{212, 182, pump.x + 30}, {218, 164, 70}, {232, 148, 104}}, 8), [](float) { return 18.f; }, 24));
  B.add("Water pump", "Driven by the fan belt. A drip from the small hole underneath means the seal has gone.", enamel, wp);
  B.add("Bottom radiator hose", "", rubber, tubeR(smooth({{229, 151, 98}, {246, 130, 134}, {272, 96, 156}, {306, 66, 160}}, 9), [](float) { return 22.f; }, 24, false));

  Soup th;
  th.add(extrude(roundCorners({{-38, 0}, {0, -30}, {38, 0}, {0, 30}}, 13, 5), 12, 2).on(aim({216, 333, -4}, {0, 1, 0}) * RX(-kPiF / 2)));
  th.add(tubeR(smooth({{216, 342, -4}, {218, 362, -4}, {236, 378, -4}, {268, 384, -4}}, 8), [](float t) { return t > 0.88f ? 21.f : 18.5f; }, 26));
  B.add("Thermostat housing", "The thermostat sits just below, in the nose of the head.", alloy, th);
  B.add("Top radiator hose", "", rubber, tubeR(smooth({{250, 383, -4}, {290, 386, -4}, {326, 376, -4}, {356, 352, -4}}, 10), [](float) { return 23.f; }, 26, false));

  // sump
  Poly sd = roundCorners({{188, -52}, {188, -88}, {62, -96}, {34, -172}, {-152, -178}, {-182, -112}, {-188, -52}}, 15, 5);
  auto mid = [](const Soup& e, float w) { return e.on(T(0, 0, -w / 2)); };
  Poly si = roundCorners({{185, -52}, {185, -85}, {60, -93}, {31, -169}, {-150, -175}, {-179, -110}, {-185, -52}}, 14, 5);
  Soup whole = mid(extrude(sd, 196, 13, 3), 196), inner = mid(extrude(si, 190, 11, 3), 190).orient().flip();
  auto noTop = [](const Soup& q) { return without(q, [](Vec3 a, Vec3 b, Vec3 c) { return a.y > -52.6f && b.y > -52.6f && c.y > -52.6f; }); };
  Soup so = noTop(whole), solidS = whole, rail;
  solidS.add(inner);
  for (float z : {104.f, -104.f}) rail.add(box({0, -54, z}, {380, 6, 20}, 2));
  so.add(rail); solidS.add(rail);
  Part& sp = B.add("Sump", "Pressed steel, deepest at the back so it clears the car's front crossmember.", enamel, so); sp.shell = true; sp.solid = bake(solidS); sp.hasSolid = true;
  Part& sn = B.add("Sump", "", bareIron, noTop(inner)); sn.shell = sn.noCap = true;
  Soup sb;
  for (int k = 0; k < 7; k++) for (float z : {-106.f, 106.f}) sb.add(bolt(10, 6), aim({171 - k * 57.f, -57, z}, {0, -1, 0}));
  sb.add(bolt(19, 11), aim({-60, -120, 97}, {0, -0.1f, 1}));
  B.add("Sump bolts and drain plug", "", zinc, sb).shell = true;
  Material oil{{0.30f, 0.13f, 0.02f}, 0, 0.05f, Liquid, {0.42f, 0.20f, 0.03f}};
  B.add("Engine oil", "Six pints, or seven and a quarter with an oil cooler fitted.", oil, mid(extrude({{44, -126}, {30, -168}, {-149, -174}, {-170, -126}}, 184, 0), 184)).shell = true;
  Soup pick = tube(smooth({{-150, 40, -46}, {-146, -40, -42}, {-120, -110, -20}, {-92, -146, 0}}, 8), 8, 14);
  pick.add(lathe({{0, 0}, {30, 0}, {34, 5}, {30, 12}, {8, 18}, {0, 18}}, 32).on(T(-92, -162, 0)));
  B.add("Oil pickup", "", zinc, pick);
}

void bottomEnd(Builder& B) {
  Soup webs, js;
  const Poly w = crankWeb(kThrow, 28, 71);
  for (int c = 0; c < 4; c++) {
    Mat4 at = RX((float)sim::kFireAt[c] * D2R);
    webs.add(extrude(w, 17, 2.2f).on(at * facing(cx[c] + 30))); webs.add(extrude(w, 17, 2.2f).on(at * facing(cx[c] - 13)));
    js.add(cyl(23.8f, 28, 0.5f, 40).on(at * aim({cx[c] - 14, kThrow, 0}, {1, 0, 0})));
  }
  js.add(axle(27, -200, 194, 1, 44)); js.add(axle(16, 192, 268, 1, 32));
  B.moving("Crankshaft", "Forged steel. Pistons 1 and 4 rise together while 2 and 3 fall. That is what gives a four its gentle buzz at speed.", forged, webs, Move::Crank);
  B.moving("Crankshaft journals", "", journal, js, Move::Crank);

  PistonSet p = makePiston(R, kCrown, 34, 10.3f, 3);
  Soup rod = makeRod(kRodL, 10.3f, 23.8f, 25);
  for (int c = 0; c < 4; c++) {
    B.moving("Piston", "Travels 3.5 inches down and back every turn. The long stroke is why an MGB pulls so well from low revs.", pistonM, p.body, Move::Piston, c, 30);
    B.moving("Piston rings", "", journal, p.rings, Move::Piston, c);
    B.moving("Gudgeon pin", "", journal, p.pin, Move::Piston, c);
    B.moving("Connecting rod", "6.5 inches between centres.", forged, rod, Move::Rod, c);
  }

  Soup fw = lathe({{0, 0}, {134, 0}, {141, 3}, {141, 22}, {134, 25}, {0, 25}}, 96).on(aim({-203, 0, 0}, {-1, 0, 0}));
  B.moving("Flywheel", "", steel, fw, Move::Crank);
  B.moving("Starter ring gear", "The starter motor's pinion throws into these teeth.", forged, gear(110, 141, 147, 12).on(facing(-213)), Move::Crank, 0, 20);
  Soup cl = lathe({{36, 32}, {56, 36}, {86, 32}, {106, 22}, {120, 18}, {122, 0}}, 72).on(aim({-228, 0, 0}, {-1, 0, 0}));
  for (int k = 0; k < 6; k++) cl.add(bolt(12).on(RX(k * 60 * D2R) * aim({-244, 113, 0}, {-1, 0, 0})));
  cl.add(ringCyl(40, 22, 12, 2).on(aim({-262, 0, 0}, {-1, 0, 0})));
  B.moving("Clutch", "Changing it means taking the engine out, which is why it is worth doing whenever yours is on the hoist.", zinc, cl, Move::Crank);

  Soup hb = roller({{0, 0}, {30, 0}, {30, 6}, {48, 8}, {50, 2}, {68, 2}, {70, 4}, {70, 15}, {68, 17}, {52, 17}, {30, 18}, {0, 18}}, {236, 0, 0}, 80);
  hb.add(roller({{0, 0}, {60, 0}, {65, 2}, {57, 8}, {65, 14}, {60, 16}, {46, 16}, {40, 10}, {0, 10}}, {254, 0, 0}, 80));
  B.moving("Crank pulley", "Drives the water pump, fan and alternator. The timing mark is a notch on its rim.", satin, hb, Move::Crank);
  B.moving("Pulley bolt", "", steel, bolt(28, 14).on(aim({264, 0, 0}, {1, 0, 0})), Move::Crank);
}

void valvetrain(Builder& B) {
  Soup cam = axle(12.5f, -180, 204, 1, 28);
  for (float x : {180.f, 0.f, -174.f}) cam.add(axle(22, x - 12, x + 12));
  for (int c = 0; c < 4; c++) for (bool ex : {false, true}) {
    float at = (float)((sim::kFireAt[c] + (ex ? sim::kExPeak : sim::kInPeak)) / 2) * D2R;
    cam.add(extrude(camLobe(ex, 14, kRatio), 15, 0.6f).on(RX(at) * facing(valveX(c, ex) + 7.5f)));
  }
  cam.add(gear(10, 14, 18, 16).on(facing(-40)));                          // skew gear that turns the distributor
  B.moving("Camshaft", "Low in the block on the carburettor side. It also turns the distributor and the oil pump.", journal, cam, Move::Cam, 0, 24);
  Soup cs = gear(44, 63.2f, 69, 8).on(facing(kChainX + 4));
  cs.add(axle(24, kChainX - 8, kChainX + 8)); cs.add(bolt(24, 10).on(aim({kChainX + 8, 0, 0}, {1, 0, 0})));
  B.moving("Cam sprocket", "Twice the teeth of the crank sprocket, so the cam turns at half speed.", steel, cs, Move::Cam, 0, 20);
  B.moving("Crank sprocket", "", steel, gear(22, 30, 35.8f, 8).on(facing(kChainX + 4)), Move::Crank, 0, 20);
  chainOn(B, loopPath({{{0, 0}, kCrankSp}, {{kCamZ, kCamY}, kCrankSp * 2}}, 40), 9.525f, 1, "");

  const Soup spr = spring(14, 2, 38, 5), ret = lathe({{4.6f, 0}, {10, -2}, {11, 0}, {17, 0.5f}, {17, 3}, {9, 5}, {7, 7}, {4.6f, 7}}, 32);
  Soup rk;
  Poly rp = roundCorners({{-37, 1}, {-33, -6}, {-20, -6}, {-11, -10}, {10, -10}, {17, -5}, {28, -3}, {28, 6}, {17, 8}, {11, 12}, {-11, 12}, {-22, 8}, {-35, 7}}, 3, 3);
  rk.add(extrude(rp, 13, 2).on(T(0, 0, -6.5f))); rk.add(cyl(13, 24, 2, 28).on(aim({0, 1, -12}, {0, 0, 1})));
  rk.add(cyl(4.5f, 24, 1, 14).on(T(23, -9, 0))); rk.add(bolt(12, 6, false).on(T(23, 7, 0)));
  rk = rk.on(RY(kPiF / 2));                                                // long arm reaches over the valve, on the plug side
  const Soup tap = lathe({{0, 0}, {10, 0}, {10.3f, 0.6f}, {10.3f, 50}, {8, 50}, {8, 14}, {0, 12}}, 28);
  for (int c = 0; c < 4; c++) for (bool ex : {false, true}) {
    float x = valveX(c, ex); int id = c * 2 + ex;
    Material vm = ex ? steel : journal; if (ex) vm.color = {0.50f, 0.43f, 0.37f};
    B.moving(ex ? "Exhaust valve" : "Intake valve", ex ? "1.34 in head." : "1.63 in head.", vm, makeValve(valveR(ex), 4.35f, kTip).on(T(x, kSeat, kVz)), Move::Valve, id);
    B.moving("Valve spring", "", steel, spr.on(T(0, 56, 0)), Move::Spring, id);
    B.moving("Spring retainer", "", zinc, ret.on(T(x, kSeat + 94, kVz)), Move::Retainer, id);
    B.moving("Rocker arm", "Set the gap here: 15 thou, engine cold, measured where the rocker meets the valve. The light ticking you hear is this gap closing.", forged, rk, Move::Rocker, id);
    Vec3 bot{x, kCamY + 32, kCamZ}, topP{x, kPivY - 9, kPivZ - 23}, d = topP - bot;
    B.moving("Pushrod", "", steel, cyl(3.6f, len(d), 1.5f, 14).on(aim(bot, d)), Move::Pushrod, id);
    B.moving("Tappet", "A plain steel bucket that rides on the cam.", journal, tap.on(T(x, kCamY + 14, kCamZ)), Move::Lifter, id);
  }
  Soup sh = axle(7.9f, -182, 182, 1, 24).on(T(0, kPivY + 1, kPivZ)), ped;
  for (float x : {139.f, 47.f, -47.f, -139.f}) { ped.add(box({x, (333 + kPivY + 12) / 2, kPivZ}, {17, kPivY + 12 - 333, 27}, 4)); ped.add(bolt(13, 9).on(T(x, kPivY + 12, kPivZ))); }
  B.add("Rocker shaft", "All eight rockers pivot on this one hollow shaft, which feeds them oil. It wears underneath, where you can't see it.", journal, sh).inside = true;
  B.add("Rocker pedestals", "", alloyFine, ped).inside = true;
}

void breathing(Builder& B) {
  Soup man, nuts, clamps;
  for (float x : {93.f, -93.f}) {
    man.add(extrude(rrect(62, 56, 12), 10, 2).on(T(x, kSeat + 25, kPortZ) * RY(kPiF)));
    man.add(tubeR(smooth({{x, kSeat + 25, kPortZ - 4}, {x, kSeat + 26, -96}, {x, kSeat + 29, -118}, {x, kSeat + 30, -132}}, 7), [](float t) { return 26 - 1.5f * t; }, 28));
    man.add(extrude(roundCorners({{-46, 0}, {-14, -30}, {14, -30}, {46, 0}, {14, 30}, {-14, 30}}, 11, 4), 9, 1.5f).on(T(x, kSeat + 30, -126) * RY(kPiF)));
  }
  man.add(tube(smooth({{93, 304, -108}, {60, 314, -108}, {-60, 314, -108}, {-93, 304, -108}}, 10), 12, 20));
  B.add("Intake manifold", "Two short alloy stubs, one for each pair of cylinders. The pipe across the middle keeps the two carburettors in balance.", alloy, man);
  for (float x : {130.f, 47.f, -47.f, -130.f}) for (float y : {kSeat + 10, kSeat + 42}) { nuts.add(bolt(14, 10), aim({x, y, -88}, {0, 0, -1})); clamps.add(cyl(14, 6, 1.5f, 24).on(aim({x, y, -83}, {0, 0, -1}))); }
  B.add("Manifold nuts", "Each thick washer holds the edge of both manifolds, so tighten them evenly.", brass, nuts); B.add("Manifold nuts", "", zinc, clamps);

  // cast iron exhaust manifold: 1 and 4 share an outlet, 2 and 3 have the other
  Soup em;
  const float ey = kSeat + 25, lz = -118, ly = 222;
  for (float x : {166.f, 0.f, -166.f}) em.add(extrude(rrect(52, 54, 11), 11, 1.5f).on(T(x, ey, kPortZ) * RY(kPiF)));
  em.add(tubeR(smooth({{166, ey, -80}, {166, ey - 3, -100}, {158, 262, lz}, {128, 234, lz}, {80, ly + 4, lz}, {34, ly - 4, lz}}, 9), [](float t) { return 18.5f + 3 * t; }, 26));
  em.add(tubeR(smooth({{-166, ey, -80}, {-166, ey - 3, -100}, {-158, 262, lz}, {-128, 234, lz}, {-60, ly + 4, lz}, {0, ly, lz}, {30, ly - 8, lz}}, 9), [](float t) { return 18.5f + 3 * t; }, 26));
  em.add(tubeR(smooth({{26, ly + 6, lz}, {30, 200, -122}, {30, 168, -130}, {30, 142, -133}}, 8), [](float t) { return 23 - 2 * t; }, 26));
  em.add(tubeR(smooth({{0, ey, -80}, {0, ey - 1, -108}, {-10, 268, -146}, {-28, 226, -160}, {-31, 180, -148}, {-30, 142, -134}}, 9), [](float t) { return 19 + 2 * t; }, 26));
  em.add(extrude(rrect(138, 60, 20), 12, 2).on(aim({0, 136, -134}, {0, 1, 0}) * RX(-kPiF / 2)));
  B.add("Exhaust manifold", "Cast iron with two outlets. Cylinders 1 and 4 share one and 2 and 3 the other, so their pulses don't get in each other's way.", rusty, em).hot = true;
  Soup dn;
  dn.add(tube(smooth({{30, 138, -134}, {28, 84, -146}, {8, 6, -164}, {-52, -74, -176}, {-150, -112, -186}, {-260, -120, -190}, {-340, -120, -182}, {-384, -120, -168}}, 10), 20, 26));
  dn.add(tube(smooth({{-30, 138, -134}, {-32, 90, -144}, {-46, 20, -152}, {-92, -62, -150}, {-170, -108, -146}, {-262, -120, -144}, {-340, -120, -152}, {-384, -120, -166}}, 10), 20, 26));
  dn.add(extrude(rrect(136, 58, 20), 9, 1.5f).on(aim({0, 126, -135}, {0, 1, 0}) * RX(-kPiF / 2)));
  dn.add(tubeR({{-366, -120, -167}, {-396, -120, -167}, {-420, -120, -167}}, [](float t) { return 31 - 8 * t; }, 28));
  B.add("Twin downpipe", "Two pipes that join under the floor.", extractor, dn).hot = true;

  // exhaust: two silencers, like the car
  Material alz = zinc; alz.color = {0.55f, 0.55f, 0.56f}; alz.rough = 0.45f;
  auto part = [&](const char* n, const char* note, Material m, const Soup& s) -> Part& { Part& q = B.add(n, note, m, s); q.muffler = true; return q; };
  Soup pp = tube({{-414, -120, -167}, {-520, -120, -167}}, 23, 28);
  pp.add(tube({{-770, -120, -167}, {-880, -120, -167}}, 22, 28));
  part("Exhaust pipe", "", extractor, pp);
  Soup mf;
  auto can = [&](float x, float l, float r) { mf.add(lathe({{0, 0}, {r * 0.55f, 0}, {r - 3, 7}, {r + 1, 9}, {r + 1, 15}, {r, 17}, {r, l - 17}, {r + 1, l - 15}, {r + 1, l - 9}, {r - 3, l - 7}, {r * 0.55f, l}, {0, l}}, 60).on(aim({x, -120, -167}, {-1, 0, 0}))); };
  can(-510, 270, 50); can(-870, 270, 54);
  part("Silencers", "One in the middle of the car and one at the back. Switch to open pipes to take them off.", alz, mf);
  auto tl = [](float r) { return tubeR(smooth({{-1132, -120, -167}, {-1180, -118, -167}, {-1230, -124, -167}, {-1280, -138, -167}}, 9), [r](float) { return r; }, 28, false); };
  Soup tail = tl(22); tail.add(tl(20).flip());
  part("Tailpipe", "", alz, tail);
  Soup hang;
  for (float x : {-560.f, -1060.f}) { hang.add(box({x, -370, -167}, {26, 350, 26}, 3)); hang.add(box({x, -184, -167}, {30, 14, 130}, 4)); hang.add(box({x, kFloorY + 6, -167}, {60, 12, 260}, 3)); }
  part("Exhaust stand", "", black, hang).stand = true;

  // a pair of SU HIF4 carburettors
  const float y = kSeat + 30, z0 = -136;
  const char* sn = "SU carburettor"; const char* st = "One of a pair of 1.5 inch HIF4s, the type fitted from late 1971. A piston inside the dome rises with airflow and pulls a tapered needle out of the jet. No chokes to swap: it adjusts itself.";
  Soup shield, body, dome, caps, trim, br;
  shield.add(box({0, y + 2, -134}, {330, 118, 2.4f}, 1)); shield.add(box({0, y - 56, -146}, {330, 2.4f, 26}, 1));
  B.add("Heat shield", "Keeps the exhaust's heat off the fuel. Without it an MGB can be hard to restart on a hot day.", zinc, shield);
  for (float x : {93.f, -93.f}) {
    Mat4 at = T(x, y, z0) * RY(kPiF);                                     // +z now points out, away from the head
    body.add(extrude(roundCorners({{-44, 0}, {-14, -29}, {14, -29}, {44, 0}, {14, 29}, {-14, 29}}, 11, 4), 8, 1.2f).on(at));
    body.add(cyl(26, 74, 2, 44).on(at * aim({0, 0, 4}, {0, 0, 1})));
    body.add(extrude(rrect(86, 62, 16), 9, 1.5f).on(at * T(0, 0, 74)));
    body.add(lathe({{0, 0}, {30, 0}, {38, 14}, {46, 18}, {46, 24}, {0, 24}}, 56).on(at * T(0, 14, 42)));
    body.add(lathe({{0, 0}, {40, 0}, {42, 3}, {42, 34}, {36, 40}, {0, 40}}, 52).on(at * T(0, -62, 42)));      // float chamber, round the jet
    body.add(box({-34, -26, 44}, {26, 34, 34}, 6).on(at));
    dome.add(lathe({{0, 0}, {46, 0}, {46, 5}, {43, 7}, {43, 27}, {40, 34}, {33, 38}, {19, 41}, {15.5f, 46}, {15, 74}, {0, 74}}, 64).on(at * T(0, 38, 42)));
    caps.add(lathe({{0, 0}, {12.5f, 0}, {12.5f, 10}, {10, 14}, {0, 15}}, 10).on(at * T(0, 112, 42)));
    for (int k = 0; k < 3; k++) trim.add(bolt(8, 5).on(at * T(0, 43, 42) * RY((k * 120 + 30) * D2R) * T(39.5f, 0, 0)));
    for (int k = 0; k < 4; k++) trim.add(bolt(7, 4).on(at * T(0, -62, 42) * RY((k * 90 + 45) * D2R) * aim({34, 0, 0}, {0, -1, 0})));
    for (float dx : {-33.f, 33.f}) { trim.add(bolt(12, 9).on(at * aim({dx, 0, 8}, {0, 0, 1}))); trim.add(bolt(11, 8).on(at * aim({dx, dx * 0.55f, 83}, {0, 0, 1}))); }
    br.add(cyl(5, 22, 1, 6).on(at * aim({44, -40, 42}, {1, 0, 0}))); br.add(cyl(4, 14, 1, 12).on(at * aim({-46, -18, 50}, {-1, 0, 0})));
    br.add(spring(7, 1.1f, 16, 5).on(at * aim({48, 0, 20}, {1, 0, 0})));
  }
  trim.add(axle(4, -150, 150, 0.6f, 16).on(T(0, y, z0 - 20)));
  trim.add(axle(3.2f, -70, 70, 0.6f, 14).on(T(0, y - 18, z0 - 26)));
  for (float x : {52.f, -52.f}) trim.add(box({x, y - 9, z0 - 23}, {6, 28, 12}, 2));
  B.add(sn, st, alloyFine, body); B.add(sn, st, polished, dome); B.add(sn, "Top the dashpot up with engine oil under this cap. If it runs dry, the engine hesitates when you put your foot down.", black, caps); B.add(sn, st, zinc, trim); B.add(sn, st, brass, br);
  Soup lv = extrude(roundCorners({{-9, -9}, {9, -9}, {7, 40}, {-7, 40}}, 6, 4), 4, 0.8f).on(T(0, 0, -2));
  lv.add(cyl(4, 12, 1, 12).on(aim({0, 34, -2}, {0, 0, 1})));
  for (int k = 0; k < 2; k++) { Part& q = B.add("Throttle lever", "Watch these when you press the pedal. Both must open together or it idles roughly.", brass, lv.on(RY(kPiF / 2))); q.move = Move::Throttle; q.idx = k; }

  // two round air cleaners, each with its own spout
  Soup can1, dark, wing;
  for (float x : {93.f, -93.f}) {
    Mat4 at = aim({x, y + 6, z0 - 84}, {0, 0, -1});
    const float r = 84;
    can1.add(lathe({{0, 0}, {r - 16, 0}, {r - 4, 5}, {r, 12}, {r, 60}, {r + 2.5f, 62}, {r + 2.5f, 66}, {r - 2, 69}, {r - 12, 74}, {46, 76}, {40, 73}, {0, 73}}, 100).on(at));
    Path sp = smooth({{x + 34, y + 66, z0 - 118}, {x + 44, y + 92, z0 - 118}, {x + 66, y + 108, z0 - 118}, {x + 100, y + 110, z0 - 118}}, 8);
    can1.add(tube(sp, 19, 28, false)); can1.add(tube(sp, 17.4f, 28, false).flip());
    dark.add(cyl(17.3f, 2, 0, 28).on(aim({x + 78, y + 110, z0 - 118}, {1, 0.05f, 0})));
    for (float dx : {-33.f, 33.f}) wing.add(bolt(13, 9).on(aim({x + dx, y + 6 + dx * 0.55f, z0 - 157}, {0, 0, -1})));
  }
  B.add("Air cleaners", "One paper filter for each carburettor. Most of the snuffling you hear comes in through the two spouts.", satin, can1, 30); B.add("Air cleaners", "", dark.p.empty() ? satin : Material{{0.002f, 0.002f, 0.002f}, 0, 0.9f, Plain, {}}, dark); B.add("Air cleaner bolts", "", zinc, wing);

  Soup hose;
  hose.add(tube(smooth({{45, y - 40, z0 - 42}, {26, y - 44, z0 - 46}, {-20, y - 44, z0 - 46}, {-138, y - 40, z0 - 42}}, 10), 5, 12));
  hose.add(tube(smooth({{-140, y - 40, z0 - 42}, {-176, y - 44, z0 - 36}, {-206, 210, -166}, {-214, 120, -160}, {-226, 60, -190}}, 10), 5, 12));
  B.add("Fuel hose", "Fuel comes from an electric pump at the back of the car. That is the ticking you hear when you turn the key.", rubber, hose);
  B.add("Breather hose", "Draws crankcase fumes from the tappet cover back into the carburettors.", rubber,
        tube(smooth({{120, 196, -108}, {140, 214, -118}, {146, 250, -130}, {136, y - 10, -160}, {122, y + 10, -170}}, 10), 8, 14));
}

void rightSide(Builder& B) {
  // distributor, turned by the camshaft through a long shaft across the block
  const Vec3 base{-40, 106, 74}, dir = norm(Vec3{0, 0.64f, 0.77f});
  Mat4 at = aim(base, dir);
  Soup body = lathe({{0, 0}, {15, 0}, {15, 24}, {12, 30}, {12, 54}, {20, 62}, {34, 68}, {37, 74}, {37, 92}, {35, 94}, {0, 94}}, 44).on(at);
  body.add(cyl(23, 13, 4, 36).on(at * aim({40, 78, 10}, {1, 0, 0.3f}))); body.add(box({35, 78, 9}, {24, 8, 13}, 2).on(at));
  B.add("Distributor", "Points type. Gap 14 to 16 thou, and timing 11 degrees before top dead centre at 1,500 rpm with the vacuum pipe off.", alloy, body).shell = true;
  Material cap1{{0.022f, 0.020f, 0.020f}, 0, 0.18f, Plain, {0.05f, 0.05f, 0.05f}};
  Soup cap = lathe({{0, 92}, {36, 92}, {37, 95}, {36, 114}, {32, 123}, {23, 127}, {0, 127}}, 44).on(at), boots;
  std::vector<Vec3> tower;
  for (int k = 0; k < 5; k++) {
    float a = (k * 90 + 20) * D2R, r = k == 4 ? 0.f : 24.f;
    Vec3 q{r * std::cos(a), 118, r * std::sin(a)};
    cap.add(cyl(7.5f, 24, 1.5f, 18).on(at * T(q)));
    boots.add(lathe({{0, 0}, {9, 0}, {9, 12}, {6, 20}, {5, 28}, {0, 28}}, 18).on(at * T(q + Vec3{0, 18, 0})));
    tower.push_back(mulP(at, q + Vec3{0, 42, 0}));
  }
  B.add("Distributor cap", "Sends the spark round in the order 1-3-4-2.", cap1, cap).shell = true;

  Material lead{{0.020f, 0.020f, 0.022f}, 0, 0.42f, Rubber, {0.1f, 0.1f, 0.1f}}, cer{{0.82f, 0.81f, 0.78f}, 0, 0.12f, Plain, {0.9f, 0.9f, 0.9f}};
  Soup leads, metal, white;
  const Vec3 d = norm(Vec3{0, 0.5f, 0.866f});
  auto tip = [&](int c) { return Vec3{cx[c] + side(c) * 3, 262, 17}; };
  for (int c = 0; c < 4; c++) {
    metal.add(cyl(6.5f, 40, 0.5f, 18).on(aim(tip(c), d))); metal.add(bolt(20, 12, true).on(aim(tip(c) + d * 58, d)));
    white.add(lathe({{0, 0}, {7.5f, 0}, {7.5f, 8}, {6, 12}, {5, 30}, {0, 30}}, 20).on(aim(tip(c) + d * 70, d)));
    boots.add(lathe({{0, 0}, {9.5f, 0}, {10, 4}, {9, 26}, {6, 34}, {0, 34}}, 20).on(aim(tip(c) + d * 84, d)));
  }
  for (int k = 0; k < 4; k++) {
    int c = sim::kFiringOrder[k] - 1;
    Vec3 e = tip(c) + d * 114, s = tower[(k + 1) % 4];
    float span = std::fabs(e.x - s.x);
    leads.add(tube(smooth({s, s + dir * (22 + 5.f * k), lerp(s, e, 0.5f) + Vec3{0, 22 + span * 0.08f, 30 + 6.f * k}, e + d * 24 + Vec3{0, 4, 0}, e}, 14), 3.8f, 12));
  }
  const Vec3 cb{-158, 150, 108};
  B.add("Ignition coil", "In the car it sits on the inner wing. It is mounted on the block here so you can see it.", alloyFine, lathe({{0, 0}, {24, 0}, {27, 3}, {27, 98}, {28.5f, 100}, {28.5f, 104}, {0, 104}}, 40).on(T(cb))).shell = true;
  Soup ct = lathe({{0, 100}, {25, 100}, {22, 112}, {11, 118}, {10, 134}, {0, 134}}, 36).on(T(cb));
  ct.add(ringCyl(30, 27, 16, 1).on(T(cb + Vec3{0, 40, 0}))); ct.add(box(cb + Vec3{0, 48, -28}, {34, 16, 30}, 3));
  B.add("Ignition coil", "", black, ct).shell = true;
  leads.add(tube(smooth({cb + Vec3{0, 130, 0}, cb + Vec3{4, 166, 12}, {-96, 300, 206}, tower[4] + dir * 28, tower[4]}, 14), 3.8f, 12));
  B.add("Plug leads", "", lead, leads).shell = true; B.add("Plug boots", "", rubber, boots).shell = true;
  const char* pn = "Champion N9Y or an equivalent, gapped to 25 thou.";
  B.add("Spark plugs", pn, zinc, metal).shell = true; B.add("Spark plugs", pn, cer, white).shell = true;

  // oil filter and its pipe from the pump at the back
  Material fil{{0.62f, 0.20f, 0.03f}, 0, 0.28f, Plain, {0.6f, 0.4f, 0.3f}};
  Soup fh = lathe({{0, 0}, {40, 0}, {44, 4}, {44, 16}, {36, 24}, {0, 26}}, 44).on(T(62, 44, 134)); fh.add(box({62, 58, 112}, {62, 28, 40}, 7));
  B.add("Oil filter head", "", alloy, fh).shell = true;
  Soup f = lathe({{0, 0}, {34, 2}, {45, 8}, {47, 15}, {47, 112}, {44, 118}, {0, 118}}, 56);
  for (int k = 0; k < 12; k++) f.add(box({0, 14, 0}, {4, 18, 92.6f}, 1.6f).on(RY(k * 15 * D2R)));
  B.add("Oil filter", "Spin-on type. Change it with the oil.", fil, f.on(T(62, -74, 134))).shell = true;
  Soup op = tube(smooth({{-166, 66, 100}, {-160, 72, 124}, {-120, 78, 134}, {-20, 80, 136}, {30, 70, 136}}, 10), 8, 16);
  op.add(cyl(13, 16, 2, 6).on(aim({-166, 66, 96}, {0, 0, 1})));
  B.add("Oil pipe", "The oil pump is at the back of the block, so this pipe carries oil forward to the filter.", steel, op).shell = true;
  Soup dip = tube(smooth({{-98, 24, 100}, {-100, 110, 112}, {-102, 200, 96}, {-102, 238, 90}}, 8), 4.5f, 12);
  dip.add(tube(smooth({{-102, 236, 90}, {-102, 262, 89}, {-90, 276, 88}, {-78, 262, 87}, {-90, 250, 87}, {-100, 260, 88}}, 8), 2.4f, 10));
  B.add("Dipstick", "", zinc, dip).shell = true;

  // alternator
  const Vec3 ac{kBeltX - 65, alt.y, alt.x};
  AltSet a = makeAlternator(ac);
  a.body.add(box({ac.x + 24, ac.y - 74, ac.z - 14}, {20, 34, 34}, 6)); a.body.add(box({ac.x + 24, ac.y + 72, ac.z - 14}, {16, 32, 26}, 5));
  B.add("Alternator", "MGBs changed from a dynamo to an alternator in late 1967.", alloy, a.body).shell = true; B.add("Alternator", "", forged, a.band).shell = true;
  { Part& q = B.add("Alternator pulley", "", zinc, a.pulley); q.move = Move::Alternator; q.shell = q.noCap = true; }
  Soup br;
  br.add(extrude(roundCorners({{30, 268}, {44, 262}, {ac.z + 10, ac.y + 80}, {ac.z - 8, ac.y + 66}, {36, 246}, {24, 254}}, 6, 4), 6, 1).on(facing(226)).orient());
  br.add(box({206, 92, 112}, {14, 24, 96}, 4)); br.add(box({160, 92, 112}, {14, 24, 96}, 4));
  B.add("Alternator brackets", "", black, br).shell = true;

  // fan and belt
  Part& wp = B.add("Water pump pulley", "", satin, roller({{0, 0}, {30, 0}, {52, 0}, {58, -8}, {61, -7}, {54, 0}, {61, 7}, {58, 8}, {52, 6}, {26, 8}, {22, 16}, {0, 16}}, {kBeltX, 0, 0}, 64)); wp.move = Move::Pump;
  Material fanM{{0.72f, 0.42f, 0.04f}, 0, 0.36f, Plain, {0.8f, 0.7f, 0.3f}};
  Soup fan = axle(44, 280, 296, 3);
  for (int k = 0; k < 7; k++) {
    std::vector<Path> rg;
    for (int j = 0; j <= 10; j++) {
      float t = j / 10.f, yy = 36 + t * 142, w = 34 + 22 * t, tw = lerp(0.72f, 0.42f, t), h = 2.2f;
      if (j == 10) w *= 0.86f;
      Path r;
      for (Vec2 q : roundCorners({{-w / 2, -h}, {w / 2, -h}, {w / 2, h}, {-w / 2, h}}, 2, 3)) {
        Vec2 v{q.x, q.y - 0.0036f * (q.x * q.x - w * w / 4)};
        r.push_back({288 + v.x * std::sin(tw) + v.y * std::cos(tw), yy, v.x * std::cos(tw) - v.y * std::sin(tw)});
      }
      rg.push_back(r);
    }
    fan.add(loft(rg, true, true).on(RX(k * 2 * kPiF / 7)));
  }
  Part& fn = B.add("Cooling fan", "Seven plastic blades, always turning with the engine. The colour here is a guess.", fanM, fan); fn.move = Move::Pump;
  Soup fb; for (int k = 0; k < 4; k++) fb.add(bolt(12, 8).on(RX((k * 90 + 45) * D2R) * aim({296, 26, 0}, {1, 0, 0})));
  B.add("Fan bolts", "", zinc, fb).move = Move::Pump;
  B.add("Fan belt", "It should give about half an inch when you press the middle of its longest run.", rubber, beltSoup(beltPath({{{0, 0}, 61}, {alt, 37}, {pump, 57}}, 22), kBeltX, 6, 3, 6));
}

void backAndStand(Builder& B) {
  auto ring = [](float x, float r, float sq) {
    Path p;
    for (int k = 0; k < 56; k++) {
      float a = 2 * kPiF * k / 56, c = std::cos(a), s = std::sin(a), q = std::pow(std::pow(std::fabs(c), sq) + std::pow(std::fabs(s), sq), -1 / sq);
      p.push_back({x, s * q * (s > 0 ? r : r * 0.96f) + 2, c * q * r});
    }
    return p;
  };
  auto shellOf = [&](float t) { return std::vector<Path>{ring(-200, 170 - t, 2.4f), ring(-214, 171 - t, 2.35f), ring(-244, 166 - t, 2.3f), ring(-290, 134 - t, 2.15f), ring(-340, 100 - t, 2.05f), ring(t > 0 ? -373 : -380, 90 - t, 2)}; };
  Soup bh = loft(shellOf(0), true, true), bi = loft(shellOf(6), true, true).orient().flip(), solid = bh, vis;
  solid.add(bi);
  auto noFront = [](const Soup& q) { return without(q, [](Vec3 a, Vec3 b, Vec3 c) { return a.x > -200.5f && b.x > -200.5f && c.x > -200.5f; }); };
  { Material dark = alloy; dark.color = {0.30f, 0.30f, 0.31f}; dark.rough = 0.6f; Part& q = B.add("Bell housing", "", dark, noFront(bi)); q.shell = q.noCap = true; }
  vis = noFront(bh);
  for (int k = 0; k < 10; k++) {
    float a = k * 36 * D2R; Vec3 dv{0, std::sin(a), std::cos(a)};
    Soup rib = box({0, 0, 0}, {126, 7, 13}, 3).on(T(-286, 2 + dv.y * 134, dv.z * 134) * RX(-a) * RY(-0.56f));
    vis.add(rib); solid.add(rib);
  }
  Part& bp = B.add("Bell housing", "Part of the gearbox casing. The four-speed box and overdrive, if yours has it, carry on behind.", alloy, vis); bp.shell = true; bp.solid = bake(solid); bp.hasSolid = true;
  Poly pl; for (Vec3 v : ring(0, 174, 2.4f)) pl.push_back({v.z, v.y});
  B.add("Engine back plate", "", satin, extrude(pl, 5, 1).on(facing(-194))).shell = true;
  Soup ge = lathe({{0, 0}, {80, 0}, {84, 3}, {84, 11}, {60, 13}, {38, 15}, {36, 36}, {0, 36}}, 56).on(aim({-380.6f, 0, 0}, {-1, 0, 0}));
  ge.add(axle(15, -450, -404));
  B.add("Gearbox input", "", steel, ge);
  Soup sm = lathe({{0, 0}, {30, 0}, {38, 6}, {38, 118}, {34, 124}, {30, 138}, {0, 138}}, 40).on(aim({-62, -2, 134}, {-1, 0, 0}));
  sm.add(cyl(20, 78, 4, 32).on(aim({-84, 46, 128}, {-1, 0, 0})));
  B.add("Starter motor", "Tucked low on the right, under the distributor.", black, sm).shell = true;

  Soup sd, cas, near;
  for (float z : {-1.f, 1.f}) {
    Soup& leg = z > 0 ? near : sd;
    leg.add(steelBeam({120, -470, z * 214}, {120, -20, z * 214}));
    leg.add(box({120, -16, z * 172}, {80, 14, 112}, 3)); leg.add(box({120, -16, z * 128}, {80, 60, 14}, 3));
    sd.add(steelBeam({-340, -470, z * 214}, {-340, -160, z * 214})); sd.add(steelBeam({-430, -470, z * 214}, {320, -470, z * 214}));
  }
  sd.add(steelBeam({-340, -166, -214}, {-340, -166, 214})); sd.add(box({-340, -128, 0}, {60, 50, 120}, 4));
  for (float x : {120.f, -340.f}) sd.add(steelBeam({x, -470, -214}, {x, -470, 214}));
  for (float x : {-405.f, 295.f}) for (float z : {-214.f, 214.f}) { cas.add(castor({x, kFloorY + 30, z})); sd.add(castorFork(x, z)); }
  B.add("Display stand", "", black, sd).stand = true;
  { Part& q = B.add("Display stand", "", black, near); q.stand = q.shell = true; }
  B.add("Castors", "", rubber, cas).stand = true;
}
}  // namespace

Model buildModel() {
  Builder B;
  B.m.parts.reserve(400);
  block(B); head(B); coverAndFront(B); bottomEnd(B); valvetrain(B); breathing(B); rightSide(B); backAndStand(B);
  std::vector<std::vector<Vec3>> sp;
  for (int c = 0; c < 4; c++) sp.push_back({{cx[c] + side(c) * 3, 260, 14}});
  gasAndSpark(B, R, sp);
  room(B, {0.60f, 0.53f, 0.38f});
  return std::move(B.m);
}

Mat4 partTransform(const Part& p, double th, float throttle, const Model& M) {
  auto lift = [&](int id) { return (float)sim::valveLift(th - sim::kFireAt[id / 2], !(id & 1)) * 1000; };
  const float t = (float)(th * kPiF / 180);
  const int c = p.idx / 2; const bool ex = p.idx & 1;
  switch (p.move) {
    case Move::Crank: return mm(RX(-t));
    case Move::Cam: return mm(T(0, kCamY, kCamZ) * RX(-t / 2));
    case Move::Piston: case Move::Rod: {
      float a = (float)((th - sim::kFireAt[p.idx]) * kPiF / 180);
      Mat4 m = T(cx[p.idx], kDeck - 0.6f - kCrown - (float)sim::pistonFromTdc(a) * 1000, 0);
      if (p.move == Move::Rod) m = m * RX(std::asin(kThrow * std::sin(a) / kRodL));
      return mm(m);
    }
    case Move::Valve: case Move::Retainer: return mm(T(0, -lift(p.idx), 0));
    case Move::Spring: { float k = 1 - lift(p.idx) / 38; return mm(T(valveX(c, ex), kSeat + 56 * (1 - k), kVz) * S(1, k, 1)); }
    case Move::Rocker: return mm(T(valveX(c, ex), kPivY, kPivZ) * RX(std::atan(lift(p.idx) / kArm) - 0.05f));
    case Move::Pushrod: case Move::Lifter: return mm(T(0, lift(p.idx) / kRatio, 0));
    case Move::Chain: return chainAt(M, p.idx, th, kCrankSp, kChainX);
    case Move::Pump: return mm(T(0, pump.y, pump.x) * RX(-t * 61 / 57));
    case Move::Alternator: return mm(T(kBeltX - 65, alt.y, alt.x) * RX(-t * 61 / 37));
    case Move::Throttle: return mm(T(p.idx ? -146 : 146, kSeat + 30, -156) * RX(2.2f - throttle * 1.3f));
    case Move::Gas: {
      float a = (float)((th - sim::kFireAt[p.idx]) * kPiF / 180), y = kDeck - 0.4f - (float)sim::pistonFromTdc(a) * 1000;
      return mm(T(cx[p.idx], y, 0) * S(1, std::max(3.f, kSeat - 1 - y), 1));
    }
    default: return Mat4{};
  }
}
#endif
