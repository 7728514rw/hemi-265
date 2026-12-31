// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Engines to look at and listen to: Hemi 265, Hemi 245, MGB GT 1800 and CLK 240 V6. spec.hpp says which one this is.
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include "engine_sim.hpp"
#include "text.hpp"

namespace {
const char* const kName = kMgb ? "MGB GT 1800" : kClk ? "CLK 240 V6" : kBa ? "BA Falcon E-Gas" : kBlack ? "Hemi 265 Black" : kWhite ? "Hemi 265 White" : k245 ? "Hemi 245" : "Hemi 265";
const Color ink{0.035f, 0.033f, 0.030f}, paper{0.965f, 0.945f, 0.89f}, mustard{0.93f, 0.66f, 0.10f}, dim{0.62f, 0.60f, 0.55f}, edge{0.30f, 0.29f, 0.27f}, hot{0.92f, 0.20f, 0.09f};
Color fade(Color c, float a) { c.a *= a; return c; }

struct Hit { float x, y, w, h; std::function<void()> go; };

struct App {
  SDL_Window* win = nullptr;
  SDL_AudioStream* audio = nullptr;
  std::unique_ptr<sim::Engine> eng = std::make_unique<sim::Engine>();
  Model model;
  Renderer gfx;
  Canvas ui;
  std::vector<Hit> hits;
  float W = 1440, H = 900, density = 2;

  // camera
  float yaw = rad(150), pitch = rad(7), dist = per(1.95f, 2.15f, 1.92f, 2.15f, 2.20f), yawT = yaw, pitchT = pitch, distT = dist;
  const Vec3 home{0.02f, per(0.05f, 0.10f, 0.10f, 0.12f, 0.12f), 0};      // the 245 stands taller, with its air cleaner on top
  Vec3 at = home, atT = home;
  bool wander = true;

  // state
  int look = 0;                 // 0 whole, 1 cutaway, 2 moving parts
  int speed = 0;                // 0 real, 1 a tenth, 2 a fiftieth
  bool speedTouched = false;
  float cut = 0.30f;
  double theta = 40;
  bool space = false, dragPedal = false, dragCam = false, dragVol = false;
  float pedal = 0, volume = 0.8f, startHold = 0, needle = 0;
  bool starting = false, graph = false;
  int dynoSerial = 0;
  float rock = 0, rockV = 0, roll = 0;
  float mx = 0, my = 0, still = 0;
  int hover = -1;
  std::string tip, tipNote;
  Uint64 last = 0;
  double t = 0;

  bool busy() const { return eng->ctl.mode.load() != 0; }
  bool on() const { return eng->ctl.ignition.load(); }

  void startStop() {
    if (on()) { eng->ctl.mode = 0; eng->ctl.ignition = false; eng->ctl.starter = false; starting = false; return; }
    eng->ctl.ignition = true; starting = true; startHold = 0;
  }
  void run(int mode) {
    if (busy()) { eng->ctl.mode = 0; return; }
    if (!on()) startStop();
    pending = mode;
    if (mode == 1) graph = true;
  }
  int pending = 0;
  void setLook(int l) {
    look = l;
    wander = false;
    if (l == 1) { yawT = rad(14); pitchT = rad(6); distT = per(1.62f, 1.75f, 1.52f, 1.62f, 1.82f); atT = {0.0f, per(0.10f, 0.14f, 0.12f, 0.08f, 0.13f), 0}; if (!speedTouched) speed = 1; }
    if (l == 2) { yawT = rad(kClk ? 52 : kBa ? 36 : 28); pitchT = rad(kClk ? 12 : 9); distT = per(1.45f, 1.45f, 1.32f, 1.50f, 1.72f); atT = {0.0f, kBa ? 0.15f : 0.12f, 0}; if (!speedTouched) speed = 1; }
    if (l == 0) { atT = home; distT = std::max(distT, per(1.85f, 2.10f, 1.85f, 2.10f, 2.10f)); if (!speedTouched) speed = 0; }
    yaw = std::remainder(yaw, 2 * kPiF);
  }

  inline static std::atomic<double> worst{0}, spent{0}, made{0};   // audio timing, for --selftest
  static void SDLCALL feed(void* u, SDL_AudioStream* st, int need, int) {
    auto* e = (sim::Engine*)u;
    Uint64 t0 = SDL_GetTicksNS(); int total = need / 8;
    float buf[1024];
    int frames = need / 8;
    while (frames > 0) {
      int n = std::min(frames, 512);
      e->render(buf, n);
      SDL_PutAudioStreamData(st, buf, n * 8);
      frames -= n;
    }
    if (total > 0) {
      double s = (SDL_GetTicksNS() - t0) * 1e-9, len = total / 48000.0;
      worst = std::max(worst.load(), s / len); spent = spent + s; made = made + len;
    }
  }

  void tick(float dt) {
    t += dt;
    auto& tel = eng->tel;
    // starting: hold the key until it catches
    if (starting) {
      startHold += dt;
      eng->ctl.starter = startHold > 0.12f;
      if ((tel.rpm > 620 && startHold > 0.5f) || startHold > 4) { eng->ctl.starter = false; starting = false; }
    }
    if (pending && !starting && tel.running && tel.rpm < 1400) { eng->ctl.mode = pending; pending = 0; }
    if (!on()) pending = 0;
    float want = space ? 1.f : 0.f;
    if (!dragPedal) pedal += clampf(want - pedal, -dt * 6, dt * (pedal < 0.35f ? 1.6f : 2.6f));
    eng->ctl.pedal = pedal;
    eng->ctl.volume = volume * volume * 1.15f;

    // camera
    if (wander) yawT += dt * 0.055f;
    float k = 1 - std::exp(-dt * 5.5f);
    yaw += (yawT - yaw) * k; pitch += (pitchT - pitch) * k; dist += (distT - dist) * k; at = lerp(at, atT, k);
    float cutT = look == 1 ? 0.f : 0.30f;
    cut += (cutT - cut) * (1 - std::exp(-dt * 3.2f));
    if (look != 1 && cut > 0.285f) cut = 0.30f;
    if (look == 1 && cut < 0.0006f) cut = 0;
    // the V6 rolls over on its stand so the bank being cut stands upright
    float rollT = kClk && look == 1 ? rad(-45) : 0;
    roll += (rollT - roll) * (1 - std::exp(-dt * 3.2f));
    if (std::fabs(roll - rollT) < 0.0005f) roll = rollT;

    // crank angle on screen: true speed, or slowed so you can follow it
    const float slow[3] = {1, 0.1f, 0.02f};
    theta = std::fmod(theta + tel.omega.load() * 180 / kPiF * dt * slow[speed] + 720, 720.0);

    // torque reaction rocks the block on its mounts
    float push = -tel.torque.load() * 0.00042f + (tel.running ? 0.010f * std::sin((float)t * 41) * std::exp(-tel.rpm / 900.f) : 0);
    rockV += (push - rock) * 420 * dt - rockV * 13 * dt;
    rock += rockV * dt;
    rock = clampf(rock, -0.05f, 0.05f);

    // needle has a little weight to it
    needle += (tel.rpm - needle) * (1 - std::exp(-dt * 16));
    listen();
  }

  // What you hear depends on where you're standing.
  void listen() {
    Vec3 eye = cam().eye, right = norm(cross(norm(at - eye), Vec3{0, 1, 0}));
    bool open = eng->ctl.openPipes;
    auto set = [&](Vec3 src, float ref, std::atomic<float>& g, std::atomic<float>& p, float lo, float hi, Vec3 face) {
      Vec3 d = src - eye;
      float l = std::max(0.35f, len(d)), facing = 0.72f + 0.28f * dot(norm(d * -1), face);
      g = clampf(ref / l * facing, lo, hi);
      p = clampf(dot(d * (1 / l), right) * 0.75f, -0.75f, 0.75f);
    };
    set(per(Vec3{0, 0.31f, -0.40f}, Vec3{0.24f, 0.47f, -0.13f}, Vec3{0.08f, 0.40f, -0.26f}, Vec3{0.33f, 0.34f, 0}, Vec3{0.30f, 0.42f, -0.24f}), 1.75f, eng->ctl.gainIntake, eng->ctl.panIntake, 0.35f, 2.2f, per(Vec3{0, 0, -1}, Vec3{0.8f, 0.6f, 0}, Vec3{0.3f, 0.3f, -0.9f}, Vec3{0.9f, 0.3f, 0}, Vec3{0.8f, 0.2f, -0.5f}));
    set(open ? Vec3{-0.5f, -0.1f, -0.2f} : Vec3{-1.25f, -0.13f, -0.14f}, 1.7f, eng->ctl.gainExhaust, eng->ctl.panExhaust, 0.45f, 1.9f, open ? Vec3{-0.7f, 0, -0.7f} : Vec3{-1, 0, 0});
    set({0.05f, 0.25f, 0.05f}, 1.6f, eng->ctl.gainMech, eng->ctl.panMech, 0.4f, 2.2f, {0.3f, 0.6f, 0.6f});
  }

  View cam() {
    View v;
    v.at = at;
    v.eye = at + Vec3{std::sin(yaw) * std::cos(pitch), std::sin(pitch), std::cos(yaw) * std::cos(pitch)} * dist;
    float asp = W / H;
    v.fov = asp < 1.5f ? 2 * std::atan(std::tan(rad(33) / 2) * 1.5f / asp) : rad(33);
    v.eye.y = std::max(v.eye.y, kFloorY * 0.001f + 0.06f);
    v.at.y -= 0.075f * dist / 1.9f;        // leave room for the dash
    v.eye.y -= 0.075f * dist / 1.9f;
    v.theta = theta; v.throttle = eng->tel.throttle; v.cut = cut; v.exhaustK = eng->tel.exhaustK;
    v.time = (float)std::fmod(t, 1000.0);
    v.movingOnly = look == 2; v.openPipes = eng->ctl.openPipes || std::fabs(roll) > 0.004f || (kClk && look == 1);      // it can't roll over with the exhaust on
    v.roll = roll;
    v.firing = eng->tel.running;
    v.glowGas = 0.45f + 0.75f * clampf(eng->tel.torque.load() / per(300, 300, 140, 240, 370), 0, 1);
    v.hover = hover;
    v.shake = T(0, -0.02f, 0) * RX(rock + roll) * T(0, 0.02f, 0);
    return v;
  }

  // which part is under the pointer
  void pick(const View& v) {
    hover = -1; tip.clear(); tipNote.clear();
    if (my > H - 150 || dragCam) return;
    Vec3 f = norm(v.at - v.eye), r = norm(cross(f, {0, 1, 0})), u = cross(r, f);
    float th = std::tan(v.fov / 2), nx = (2 * mx / W - 1) * th * W / H, ny = (1 - 2 * my / H) * th;
    Vec3 d = norm(f + r * nx + u * ny);
    float best = 1e9f;
    for (size_t i = 0; i < model.parts.size(); i++) {
      const Part& p = model.parts[i];
      if (p.mat.pattern >= Wall && p.mat.pattern <= GasGlow) continue;
      if (p.mat.pattern == SparkGlow || (p.muffler && v.openPipes) || (v.movingOnly && !p.inside)) continue;
      Mat4 inv = rigidInverse((p.stand ? Mat4{} : v.shake) * (p.move == Move::Spring ? Mat4{} : partTransform(p, v.theta, v.throttle, model)));
      if (p.move == Move::Spring) continue;
      Vec3 o = mulP(inv, v.eye), q = mulD(inv, d);
      float t0 = 0, t1 = best;
      auto slab = [&](float oo, float dd, float lo, float hi) {
        if (std::fabs(dd) < 1e-9f) { if (oo < lo || oo > hi) t1 = -1; return; }
        float a = (lo - oo) / dd, b = (hi - oo) / dd;
        t0 = std::max(t0, std::min(a, b)); t1 = std::min(t1, std::max(a, b));
      };
      slab(o.x, q.x, p.mesh.lo.x, p.mesh.hi.x); slab(o.y, q.y, p.mesh.lo.y, p.mesh.hi.y); slab(o.z, q.z, p.mesh.lo.z, p.mesh.hi.z);
      if (t0 > t1) continue;
      bool sawn = p.shell && v.cut < 0.27f && !v.movingOnly;
      for (size_t k = 0; k < p.mesh.i.size(); k += 3) {
        Vec3 a = p.mesh.v[p.mesh.i[k]].p, e1 = p.mesh.v[p.mesh.i[k + 1]].p - a, e2 = p.mesh.v[p.mesh.i[k + 2]].p - a;
        Vec3 h = cross(q, e2); float det = dot(e1, h);
        if (std::fabs(det) < 1e-12f) continue;
        Vec3 s = o - a; float uu = dot(s, h) / det;
        if (uu < 0 || uu > 1) continue;
        Vec3 g = cross(s, e1); float vv = dot(q, g) / det;
        if (vv < 0 || uu + vv > 1) continue;
        float tt = dot(e2, g) / det;
        if (tt < 0.02f || tt >= best) continue;
        if (sawn && v.sawnAway(v.eye + d * tt)) continue;
        best = tt; hover = (int)i;
      }
    }
    if (hover >= 0) {
      const Part& p = model.parts[hover];
      tip = p.name; tipNote = p.note;
      if (p.move == Move::Piston || p.move == Move::Rod) tip += " " + std::to_string(p.idx + 1);
      if (p.stand) hover = -1, tip.clear();
    }
  }

  // ------------------------------------------------------------ the dash
  void button(float x, float y, float w, float h, const std::string& s, bool lit, std::function<void()> go, bool enabled = true) {
    bool over = mx >= x && mx < x + w && my >= y && my < y + h && enabled;
    Color bg = lit ? mustard : over ? Color{0.21f, 0.20f, 0.185f} : Color{0.125f, 0.12f, 0.11f};
    ui.rect(x, y, w, h, 4, bg);
    if (!lit) ui.rect(x, y, w, h, 4, edge, 1);
    ui.text(Label, x + w / 2, y + h / 2 + 4.6f, s, lit ? ink : enabled ? paper : fade(dim, 0.6f), 0.5f);
    if (enabled) hits.push_back({x, y, w, h, std::move(go)});
  }
  void choices(float x, float y, const char* title, const std::vector<std::pair<std::string, float>>& o, int cur, const std::function<void(int)>& set) {
    ui.text(Small, x, y - 8, title, dim);
    for (size_t i = 0; i < o.size(); i++) {
      button(x, y, o[i].second, 30, o[i].first, (int)i == cur, [set, i] { set((int)i); });
      x += o[i].second + 5;
    }
  }

  // Pop-up panel. On the black wall it needs an outline to be seen.
  void card(float x, float y, float w, float h, float r) {
    if (kBlack) ui.rect(x - 1, y - 1, w + 2, h + 2, r + 1, edge);
    ui.rect(x, y, w, h, r, fade(ink, kBlack ? 1.f : 0.95f));
  }
  void dash() {
    auto& tel = eng->tel;
    const float dh = 128, y0 = H - dh;
    ui.rect(-4, y0, W + 8, dh + 8, 0, ink);
    if (!kWhite) ui.rect(-4, y0 - 9, W + 8, 3.5f, 0, kBlack ? mustard : ink);                    // the decal's pinstripe

    // tacho
    float cx = 118, cy = H - 100, R = 92;
    ui.rect(cx - R - 7, cy - R - 7, 2 * R + 14, 2 * R + 14, R + 7, ink);
    ui.rect(cx - R - 2, cy - R - 2, 2 * R + 4, 2 * R + 4, R + 2, {0.55f, 0.54f, 0.51f}, 2);
    ui.rect(cx - R, cy - R, 2 * R, 2 * R, R, {0.055f, 0.053f, 0.05f});
    auto ang = [](float rpm) { return rad(222 - 264 * rpm / sim::kTachMax); };
    auto pt = [&](float a, float r) { return Vec2{cx + r * std::cos(a), cy - r * std::sin(a)}; };
    for (int i = 0; i <= sim::kTachMax / 100; i += 2) {
      bool big = i % 10 == 0; float a = ang(i * 100);
      Vec2 p = pt(a, R - 5), q = pt(a, R - (big ? 17 : 11));
      ui.line(p.x, p.y, q.x, q.y, big ? 1.3f : 0.6f, i >= sim::kRedline / 100 ? hot : paper);
      if (big) { Vec2 n = pt(a, R - 29); ui.text(Heavy, n.x, n.y + 6, std::to_string(i / 10), i >= sim::kRedline / 100 ? hot : paper, 0.5f); }
    }
    char b[96];
    ui.text(Small, cx, cy - 28, "rpm \u00d7 1000", dim, 0.5f);
    snprintf(b, sizeof b, "%d", (int)std::lround(tel.rpm / 10) * 10);
    ui.text(Big, cx, cy + 62, b, paper, 0.5f);
    float a = ang(clampf(needle, 0, sim::kTachMax));
    Vec2 tipP = pt(a, R - 14), tail = pt(a + kPiF, 16);
    ui.line(tail.x, tail.y, tipP.x, tipP.y, 1.7f, mustard);
    ui.rect(cx - 8, cy - 8, 16, 16, 8, {0.20f, 0.195f, 0.18f});

    // key and pedal
    float x = 236, y = y0 + 38;
    bool lit = on();
    bool overS = mx >= x && mx < x + 104 && my >= y && my < y + 62;
    float pulse = lit ? 0 : 0.5f + 0.5f * std::sin((float)t * 3.2f);
    Color sb = lit ? (overS ? Color{0.26f, 0.25f, 0.23f} : Color{0.16f, 0.155f, 0.145f}) : Color{0.93f, 0.66f + 0.06f * pulse, 0.10f + 0.10f * pulse};
    ui.rect(x, y, 104, 62, 5, sb);
    if (lit) ui.rect(x, y, 104, 62, 5, edge, 1);
    ui.text(Big, x + 52, y + 40, starting ? "\u00b7 \u00b7 \u00b7" : lit ? "STOP" : "START", lit ? paper : ink, 0.5f);
    hits.push_back({x, y, 104, 62, [this] { startStop(); }});
    ui.text(Small, x, y - 8, "Ignition", dim);

    x += 122;
    float pw = clampf(W - 1012, 160, 460);
    ui.text(Small, x, y - 8, "Throttle: hold the space bar, or drag", dim);
    ui.rect(x, y, pw, 30, 4, {0.125f, 0.12f, 0.11f}); ui.rect(x, y, pw, 30, 4, edge, 1);
    float th = busy() ? tel.throttle.load() : pedal;
    if (th > 0.004f) ui.rect(x + 3, y + 3, std::max(6.f, (pw - 6) * th), 24, 2.5f, on() ? mustard : Color{0.4f, 0.38f, 0.33f});
    pedalBox = {x, y, pw, 30, nullptr};
    // firing order, lighting up as each cylinder fires
    float fx = x;
    for (int k = 0; k < sim::kCyl; k++) {
      int c = sim::kFiringOrder[k] - 1;
      double cyc = sim::wrap720(theta - sim::kFireAt[c]);
      float g = tel.running ? (speed == 0 ? 0.35f : (float)std::exp(-cyc / 55)) : 0;
      if (speed == 0 && tel.running) g = tel.rpm > 1500 ? 0.75f : (cyc < 130 ? 0.9f : 0.12f);
      Color cc{lerp(0.42f, mustard.r, g), lerp(0.40f, mustard.g, g), lerp(0.37f, mustard.b, g)};
      ui.text(Big, fx + 7, y + 60, std::to_string(c + 1), cc, 0.5f);
      fx += 27;
    }
    ui.text(Small, fx + 5, y + 57, "firing order", dim);

    // choices
    x += pw + 26;
    choices(x, y, "Show", {{"Whole", 58}, {"Cutaway", 70}, {"Moving parts", 98}}, look, [this](int i) { setLook(i); });
    float x2 = x + 254;
    choices(x2, y, "Picture speed", {{"Real", 48}, {"1/10", 48}, {"1/50", 48}}, speed, [this](int i) { speed = i; speedTouched = true; });
    float x3 = x2 + 176;
    choices(x3, y, "Exhaust", {{kMgb ? "Silencer" : "Muffler", 68}, {"Open pipes", 86}}, eng->ctl.openPipes ? 1 : 0, [this](int i) { eng->ctl.openPipes = i == 1; });

    float yb = y + 36;
    int m = tel.mode;
    button(x, yb, 112, 26, m == 1 ? "Stop dyno run" : "Dyno run", m == 1 || pending == 1, [this] { run(1); }, m != 2);
    button(x + 117, yb, 124, 26, m == 2 ? "Back off" : "Drive the quarter", m == 2 || pending == 2, [this] { run(2); }, m != 1);
    ui.text(Small, x2, yb + 18, "Volume", dim);
    ui.rect(x2 + 48, yb + 11.5f, 100, 3, 1.5f, edge); ui.rect(x2 + 48, yb + 11.5f, 100 * volume, 3, 1.5f, paper);
    ui.rect(x2 + 48 + 100 * volume - 6, yb + 7, 12, 12, 6, paper);
    volBox = {x2 + 40, yb, 116, 26, nullptr};
    if (W > x3 + 160) ui.text(Small, x3, yb + 18, "Drag to walk round it", dim);
  }

  void readouts() {
    auto& tel = eng->tel;
    char b[96];
    int m = tel.mode;
    if (m == 2 || (tel.quarter > 0 && t - lastDrive < 14)) {
      if (m == 2) lastDrive = t;
      float w = 250, x = W - w - 22, y = 22;
      card(x, y, w, 148, 6);
      if (m == 2) snprintf(b, sizeof b, "%d", (int)std::lround(tel.speedKmh)); else snprintf(b, sizeof b, "%.0f", tel.quarterKmh.load());
      ui.text(Digits, x + 18, y + 46, b, paper);
      ui.text(Small, x + 22 + ui.width(Digits, b), y + 46, m == 2 ? "km/h" : "km/h at the line", dim);
      if (tel.gear > 0) { snprintf(b, sizeof b, "%d", tel.gear.load()); ui.text(Digits, x + w - 18, y + 46, b, mustard, 1); ui.text(Small, x + w - 40, y + 46, "gear", dim, 1); }
      auto row = [&](float yy, const char* n, float v, const char* f, const char* real) {
        ui.text(Label, x + 18, yy, n, paper);
        if (v > 0) snprintf(b, sizeof b, f, v); else snprintf(b, sizeof b, "\u2013");
        ui.text(Label, x + w - 18, yy, b, v > 0 ? mustard : dim, 1);
        (void)real;
      };
      row(y + 76, "0\u2013100 km/h", tel.zeroTo100, "%.1f s", "");
      row(y + 98, "Quarter mile", tel.quarter, "%.1f s", "");
      ui.text(Small, x + 18, y + 128, kMgb ? "Estimate: the standard four-speed" : kClk ? "Estimate: the five-speed automatic" : kBa ? "Estimate: the four-speed automatic" : k245 ? "Estimate: a manual sedan on a 3.23 axle" : "Road tests of the E49: about 14.4 s", dim);
      return;
    }
    if (graph) dynoCard();
  }
  double lastDrive = -100;

  void dynoCard() {
    auto& tel = eng->tel;
    const float w = 392, h = 282, x = W - w - 22, y = 22;
    card(x, y, w, h, 6);
    ui.text(Heavy, x + 18, y + 30, "Dyno run", paper);
    hits.push_back({x + w - 40, y + 8, 32, 30, [this] { graph = false; }});
    ui.line(x + w - 28, y + 19, x + w - 19, y + 28, 0.9f, dim); ui.line(x + w - 19, y + 19, x + w - 28, y + 28, 0.9f, dim);
    const float gx = x + 44, gy = y + 48, gw = w - 66, gh = 150;
    auto X = [&](float r) { return gx + gw * (r - per(1500, 1000, 1000, 1000)) / per(4800, 4300, 5000, 5300, 4900); };
    auto Y = [&](float v) { return gy + gh * (1 - v / per(360, 360, 130, 215, 430)); };
    char b[96];
    for (int v = 0; v <= per(300, 300, 120, 200, 400); v += per(100, 100, 40, 50, 100)) { ui.rect(gx, Y((float)v), gw, 1, 0, {0.20f, 0.195f, 0.18f}); snprintf(b, sizeof b, "%d", v); ui.text(Small, gx - 8, Y((float)v) + 4, b, dim, 1); }
    for (int r = 2000; r <= per(6000, 5000, 6000, 6000, 5000); r += 1000) { snprintf(b, sizeof b, "%d", r); ui.text(Small, X((float)r), gy + gh + 16, b, dim, 0.5f); }
    float bt = 0, bh = 0; int rt = 0, rh = 0; Vec2 pt{}, ph{}; bool any = false; float lx = 0, lt = 0, lh = 0;
    std::array<float, sim::kDynoBins> nm;
    for (int i = 0; i < sim::kDynoBins; i++) nm[i] = tel.dynoNm[i];
    const int i0 = per(15, 11, 11, 12);
    for (int i = i0; i < 62; i++) {
      if (nm[i] <= 0) continue;
      float s = nm[i], n = 1;
      for (int k : {i - 1, i + 1}) if (k >= i0 && nm[k] > 0) { s += nm[k]; n++; }
      float lb = s / n * (kBa ? 1 : 0.73756f), hp = lb * i * 100 / (kBa ? 9549.f : 5252.f);      // the Falcon's card is in Nm and kW, as Ford gave them
      if (lb > bt) bt = lb, rt = i * 100;
      if (hp > bh) bh = hp, rh = i * 100;
      Vec2 a{X(i * 100.f), Y(lb)}, c{X(i * 100.f), Y(hp)};
      if (any) { ui.line(pt.x, pt.y, a.x, a.y, 1.1f, mustard); ui.line(ph.x, ph.y, c.x, c.y, 1.1f, paper); }
      pt = a; ph = c; any = true; lx = X(i * 100.f); lt = lb; lh = hp;
    }
    (void)lx; (void)lt; (void)lh;
    float ky = y + h - 46;
    if (any) {
      ui.line(gx, ky - 4, gx + 14, ky - 4, 1.4f, mustard);
      snprintf(b, sizeof b, kBa ? "Torque  %.0f Nm at %d" : "Torque  %.0f lb\u00b7ft at %d", bt, rt); ui.text(Label, gx + 22, ky, b, paper);
      ui.line(gx, ky + 16, gx + 14, ky + 16, 1.4f, paper);
      snprintf(b, sizeof b, kBa ? "Power  %.0f kW at %d" : "Power  %.0f hp at %d", bh, rh); ui.text(Label, gx + 22, ky + 20, b, paper);
      ui.text(Small, x + w - 18, ky, kMgb ? "Factory 105 at 2,500" : kClk ? "Factory 177 at 4,500" : kBa ? "Factory 372 at 3,000" : k245 ? "Factory 240 at 2,000" : "Factory 320 at 4,400", dim, 1); ui.text(Small, x + w - 18, ky + 20, kMgb ? "Factory 94 at 5,500" : kClk ? "Factory 168 at 5,500" : kBa ? "Factory 156 at 4,750" : k245 ? "Factory 185 at 4,600" : "Factory 302 at 5,600", dim, 1);
    } else ui.text(Label, gx + gw / 2, gy + gh / 2, pending ? "Waiting for it to idle" : "Building load", dim, 0.5f);
  }

  void tooltip() {
    if (tip.empty() || dragCam) return;
    std::vector<std::string> lines; std::string cur;
    std::string word;
    for (char c : tipNote + " ") {
      if (c != ' ') { word += c; continue; }
      if (!cur.empty() && ui.width(Small, cur + " " + word) > 250) { lines.push_back(cur); cur = word; }
      else cur += (cur.empty() ? "" : " ") + word;
      word.clear();
    }
    if (!cur.empty()) lines.push_back(cur);
    float w = ui.width(Label, tip);
    for (auto& l : lines) w = std::max(w, ui.width(Small, l));
    w += 24; float h = 28 + 16.f * lines.size() + (lines.empty() ? 0 : 5);
    float x = mx + 18, y = my + 16;
    if (x + w > W - 8) x = mx - w - 12;
    if (y + h > H - 146) y = my - h - 10;
    card(x, y, w, h, 5);
    ui.text(Label, x + 12, y + 19, tip, mustard);
    for (size_t i = 0; i < lines.size(); i++) ui.text(Small, x + 12, y + 38 + 16.f * i, lines[i], paper);
  }

  Hit pedalBox{}, volBox{};
  static bool in(const Hit& b, float x, float y) { return x >= b.x && x < b.x + b.w && y >= b.y - 4 && y < b.y + b.h + 4; }
  void dragTo(float x) {
    if (dragPedal) pedal = clampf((x - pedalBox.x) / pedalBox.w, 0, 1);
    if (dragVol) volume = clampf((x - volBox.x - 8) / 100, 0, 1);
  }

  // The owner's name over every picture, under the dash and pop-ups.
  void watermark() {
    Color c = kWhite ? ink : paper;
    float floor = H - 128;
    ui.text(Mark, W / 2, floor * 0.80f, "HOLDFAST MAINTENANCE", fade(c, kWhite ? 0.13f : 0.24f), 0.5f);
    const char* own = "\u00a9 2026 Holdfast Maintenance";
    float w = ui.width(Label, own) + 20;
    ui.rect(W - 22 - w, floor - 43, w, 25, 4, fade(ink, 0.80f));
    ui.text(Label, W - 32, floor - 26, own, paper, 1);
  }
  void layout() { ui.clear(); hits.clear(); watermark(); dash(); readouts(); tooltip(); }

  bool event(const SDL_Event& e) {
    switch (e.type) {
      case SDL_EVENT_QUIT: return false;
      case SDL_EVENT_KEY_DOWN:
        if (e.key.mod & SDL_KMOD_GUI) break;
        if (e.key.key == SDLK_SPACE) { space = true; if (busy()) eng->ctl.mode = 0; }
        if (e.key.repeat) break;
        if (e.key.key == SDLK_S || e.key.key == SDLK_RETURN) startStop();
        if (e.key.key == SDLK_1) setLook(0);
        if (e.key.key == SDLK_2) setLook(1);
        if (e.key.key == SDLK_3) setLook(2);
        if (e.key.key == SDLK_F) SDL_SetWindowFullscreen(win, !(SDL_GetWindowFlags(win) & SDL_WINDOW_FULLSCREEN));
        break;
      case SDL_EVENT_KEY_UP: if (e.key.key == SDLK_SPACE) space = false; break;
      case SDL_EVENT_WINDOW_FOCUS_LOST: space = false; break;
      case SDL_EVENT_MOUSE_BUTTON_DOWN: {
        mx = e.button.x; my = e.button.y;
        if (e.button.button != SDL_BUTTON_LEFT) { dragCam = true; wander = false; break; }
        if (in(pedalBox, mx, my)) { dragPedal = true; if (busy()) eng->ctl.mode = 0; dragTo(mx); break; }
        if (in(volBox, mx, my)) { dragVol = true; dragTo(mx); break; }
        for (int i = (int)hits.size() - 1; i >= 0; i--)
          if (hits[i].go && in({hits[i].x, hits[i].y + 4, hits[i].w, hits[i].h - 8, nullptr}, mx, my)) { auto g = hits[i].go; g(); return true; }
        if (my < H - 130) { dragCam = true; wander = false; }
        break;
      }
      case SDL_EVENT_MOUSE_BUTTON_UP: dragCam = dragPedal = dragVol = false; break;
      case SDL_EVENT_MOUSE_MOTION:
        mx = e.motion.x; my = e.motion.y; still = 0;
        if (dragCam) { yawT -= e.motion.xrel * 0.0062f; pitchT = clampf(pitchT + e.motion.yrel * 0.005f, rad(-9), rad(78)); }
        dragTo(mx);
        break;
      case SDL_EVENT_MOUSE_WHEEL: distT = clampf(distT * std::exp(-e.wheel.y * 0.045f), 0.55f, 2.5f); wander = false; break;
      case SDL_EVENT_PINCH_UPDATE: distT = clampf(distT / std::max(0.5f, e.pinch.scale), 0.55f, 2.5f); wander = false; break;
      default: break;
    }
    return true;
  }
};

std::string resource(const char* name) {
  std::string base = SDL_GetBasePath() ? SDL_GetBasePath() : "";
  for (std::string p : {base + name, base + "../Resources/" + name, std::string("src/") + name})
    if (SDL_GetPathInfo(p.c_str(), nullptr)) return p;
  return name;
}
}  // namespace

int main(int argc, char** argv) {
  SDL_SetHint(SDL_HINT_MAC_SCROLL_MOMENTUM, "1");
  SDL_SetAppMetadata(kName, "1.0", kMgb ? "au.mgbgt1800" : kClk ? "au.clk240v6" : kBa ? "au.bafalconegas" : kBlack ? "au.hemi265black" : kWhite ? "au.hemi265white" : k245 ? "au.hemi245" : "au.hemi265");
  std::string shot = argc > 2 && !strcmp(argv[1], "--shot") ? argv[2] : "";
  if (!SDL_Init(SDL_INIT_VIDEO | (shot.empty() ? SDL_INIT_AUDIO : 0))) { SDL_Log("SDL: %s", SDL_GetError()); return 1; }
  auto app = std::make_unique<App>();
  App& a = *app;
  a.model = buildModel();
  if (shot.empty()) {
    a.win = SDL_CreateWindow(kName, 1440, 880, SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY);
    if (!a.win) { SDL_Log("window: %s", SDL_GetError()); return 1; }
    SDL_SetWindowMinimumSize(a.win, 1240, 660);
  }
  if (!a.gfx.init(a.win, resource("shaders.metal"), a.model)) {
    SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, kName, ("The graphics couldn't start: " + a.gfx.error).c_str(), a.win);
    return 1;
  }
  a.gfx.setDecal(kWhite ? std::vector<uint8_t>(4096 * 512, 0) : wallDecal(4096, 512), 4096, 512);

  if (!shot.empty()) {
    // --shot file.png [look] [seconds of running] [what: idle|rev|dyno|drive] [w] [h]
    auto arg = [&](int i, const char* d) { return argc > i ? argv[i] : d; };
    a.density = 2; a.W = (float)atof(arg(6, "1440")); a.H = (float)atof(arg(7, "880"));
    a.ui.build(2); a.gfx.setAtlas(a.ui.pixels, Canvas::kW, Canvas::kH);
    a.wander = false;
    int look = atoi(arg(3, "0")); if (look) a.setLook(look);
    double sec = atof(arg(4, "0")); std::string what = arg(5, "idle");
    float buf[1600];
    if (sec > 0) a.startStop();
    for (double t = 0; t < sec; t += 1 / 60.0) {
      if (what == "rev") a.space = t > 4;
      if (what == "dyno" && t > 4 && t < 4.02) a.run(1);
      if (what == "drive" && t > 4 && t < 4.02) a.run(2);
      a.eng->render(buf, 800); a.tick(1 / 60.f);
    }
    a.mx = (float)atof(arg(8, "-1")); a.my = (float)atof(arg(9, "-1"));
    if (sec == 0) for (int i = 0; i < 200; i++) a.tick(1 / 60.f);
    View v = a.cam();
    if (a.mx >= 0) a.pick(v);
    v.hover = a.hover;
    a.layout();
    return a.gfx.shot(v, a.ui.items, (int)(a.W * 2), (int)(a.H * 2), shot) ? 0 : 1;
  }

  SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, "512");
  SDL_AudioSpec spec{SDL_AUDIO_F32, 2, 48000};
  a.audio = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, App::feed, a.eng.get());
  if (a.audio) SDL_ResumeAudioStreamDevice(a.audio);
  else SDL_Log("no sound: %s", SDL_GetError());

  // --selftest: run the real window and audio silently for a few seconds and report
  bool test = argc > 1 && !strcmp(argv[1], "--selftest");
  if (test) a.volume = 0;
  double tt = 0, slowest = 0; int frames = 0, step = 0;
  a.last = SDL_GetTicksNS();
  bool go = true;
  while (go) {
    SDL_Event e;
    while (SDL_PollEvent(&e)) if (!a.event(e)) go = false;
    int w, h; SDL_GetWindowSize(a.win, &w, &h);
    a.W = (float)w; a.H = (float)h;
    float d = SDL_GetWindowPixelDensity(a.win);
    if (d != a.density || a.ui.pixels.empty()) { a.density = d; a.ui.build(d); a.gfx.setAtlas(a.ui.pixels, Canvas::kW, Canvas::kH); }
    Uint64 now = SDL_GetTicksNS();
    float dt = std::min(0.05f, (now - a.last) * 1e-9f);
    a.last = now;
    if (!a.audio) { static float sink[4096]; a.eng->render(sink, std::min(2048, (int)(dt * 48000))); }   // keep it running with no speakers
    a.tick(dt);
    if (test) {
      tt += dt; frames++;
      if (tt > 1) slowest = std::max(slowest, (double)dt);
      if (step == 0) { a.startStop(); step = 1; }
      if (step == 1 && tt > 3) { a.setLook(1); a.space = true; step = 2; }
      if (step == 2 && tt > 5) { a.space = false; a.setLook(2); a.eng->ctl.openPipes = true; step = 3; }
      if (tt > 8) {
        printf("%.0f frames a second, slowest frame %.1f ms, %.0f rpm at the end\n", frames / tt, slowest * 1000, a.eng->tel.rpm.load());
        printf("audio: %.1f s made, using %.0f%% of the time available, worst block %.0f%%\n", App::made.load(), 100 * App::spent / std::max(0.001, App::made.load()), 100 * App::worst);
        go = false;
      }
    }
    a.still += dt;
    View v = a.cam();
    if (a.still > 0.12f && a.still - dt <= 0.12f) a.pick(v);
    else if (a.still == dt || a.dragCam) { a.hover = -1; a.tip.clear(); }
    v.hover = a.hover;
    a.layout();
    if (!a.gfx.frame(v, a.ui.items)) SDL_Delay(8);
  }
  if (a.audio) SDL_DestroyAudioStream(a.audio);
  SDL_Quit();
  return 0;
}
