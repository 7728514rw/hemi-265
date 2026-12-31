// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
#include "engine_sim.hpp"
#include <algorithm>
#include <cstring>

namespace sim {
namespace {
constexpr double kPatm = 101325, kR = 287, kGam = 1.30, kTair = 300;
constexpr double kCv = kR / (kGam - 1), kCp = kCv * kGam;
constexpr double kAp = kPi / 4 * kBore * kBore;
constexpr double kVd = kAp * kStroke, kVc = kVd / (kCompression - 1);
constexpr double kCrankR = kStroke / 2;
constexpr double kInD = per(0.0498, 0.0467, 0.0413, 0.036, 0.035), kExD = per(0.0406, 0.0381, 0.0341, 0.041, 0.032);   // valve heads: 1.96 / 1.60 in, 245 1.84 / 1.50
constexpr double kInValves = kModern ? 2 : 1, kExValves = kBa ? 2 : 1;
constexpr double kInertia = per(0.30, 0.30, 0.16, 0.22, 0.28);                  // crank, flywheel, clutch
constexpr double kIdleRpm = per(880, 750, 740, 570, 550), kCutRpm = per(6500, 5500, 6500, 6300, 5900);
// Share of full throttle that keeps it idling: six throttles on the 265, one carburettor on the 245.
constexpr double kIdleLo = per(0.0006, 0.002, 0.0005, 0.0005), kIdleHi = per(0.02, 0.09, 0.09, 0.05), kIdleTrim = per(2.5e-6, 6e-6, 1.2e-5, 1.2e-5);
// How well the ports breathe and how much of the fuel's heat reaches the piston; tuned to the factory figures.
constexpr double kFlowIn = per(0.78, 0.84, 0.78, 0.55, 0.548), kFlowEx = per(0.80, 0.74, 0.74, 0.46, 0.436), kHeat = per(2.75e6, 2.50e6, 2.45e6, 2.72e6, 2.67e6);
constexpr double kThroatA = per(0., 2 * kPi / 4 * 0.0302 * 0.0302 * 0.84,       // 245: two 1-3/16 in venturis
                                kPi / 4 * 0.038 * 0.038 * 0.80, kPi / 4 * 0.068 * 0.068 * 0.26,    // MGB: one 1-1/2 in SU each side
                                0.0026);      // Falcon: the gas mixer narrows the throttle body

double clamp(double x, double a, double b) { return x < a ? a : x > b ? b : x; }
double lerpd(double a, double b, double t) { return a + (b - a) * t; }
double smooth(double a, double b, double x) {
  x = clamp((x - a) / (b - a), 0, 1);
  return x * x * (3 - 2 * x);
}

// Flow through a valve or throttle between a gas at pu and one at pd whose
// pressure itself rises by zr per kg/s. Solved in closed form so it can't ring.
double orifice(double pHi, double tHi, double pLoGuess, double drop, double zr, double cda) {
  if (cda < 1e-9 || drop <= 0) return 0;
  double pr = clamp(pLoGuess / pHi, 0.0, 0.9999);
  double k;
  if (pr < 0.546) {
    double choked = cda * pHi / std::sqrt(kR * tHi) * 0.667;
    k = choked / std::sqrt(std::max(pHi - pLoGuess, 1.0));
  } else {
    k = cda * std::sqrt(2 * pHi / (kR * tHi)) * (1 - 0.63 * (1 - pr));
  }
  double k2 = k * k;
  return 0.5 * k2 * (-zr + std::sqrt(zr * zr + 4 * drop / k2));
}
}  // namespace

double wrap720(double d) {
  d = std::fmod(d, 720.0);
  return d < 0 ? d + 720 : d;
}

double valveLift(double deg, bool intake) {
  if (kBa) deg -= vct.load(std::memory_order_relaxed);
  double x = wrap720(deg) - (intake ? kInPeak : kExPeak);
  x /= (intake ? kInDur : kExDur) * 0.5;
  double s = 1 - x * x;
  if (s <= 0) return 0;
  if (!k265) return (intake ? kInLift : kExLift) * std::pow(s, per(1.55, 1.55, 1.50, 1.45));      // short, quick ramps: hydraulic lifters
  return (intake ? kInLift : kExLift) * s * s * std::pow(s, 0.28);
}

double pistonFromTdc(double a) {
  double s = std::sin(a);
  return kCrankR * (1 - std::cos(a)) + kRod - std::sqrt(kRod * kRod - kCrankR * kCrankR * s * s);
}

// ---------------------------------------------------------------- Pipe
void Pipe::init(double fs, double length, double ar, double steepen, double loss, double cutoff) {
  fs_ = fs; len_ = length; area = ar; steep_ = steepen; g_ = loss;
  a_ = 1 - std::exp(-2 * kPi * cutoff / fs);
  int n = 64;
  while (n < length / 280 * fs * 1.6 + 16) n *= 2;
  fwd_.assign(n, 0); bwd_.assign(n, 0);
  mask_ = n - 1;
  setGas(300);
  df_ = db_ = base_;
}

void Pipe::setGas(double k) {
  c = std::sqrt(1.35 * kR * k);
  rho = kPatm / (kR * k);
  Z = rho * c / area;
  base_ = len_ / c * fs_;
  beta_ = steep_ * 1.17 / (rho * c * c);
}

double Pipe::pull(const std::vector<float>& b, double& d, double& lp) {
  double v = 0;
  for (int i = 0; i < 2; i++) {
    double p = w_ - d;
    int ip = (int)std::floor(p);
    double f = p - ip;
    v = b[ip & mask_] * (1 - f) + b[(ip + 1) & mask_] * f;
    double want = base_ / clamp(1 + beta_ * v, 0.74, 1.45);
    d += 0.5 * (want - d);
    if (d < 2) d = 2;
  }
  lp += a_ * (v - lp);
  return g_ * (lp - dc) + dc;
}

void Pipe::read() {
  atFar = pull(fwd_, df_, lf_);
  atNear = pull(bwd_, db_, lb_);
}

void Pipe::write(double n, double f) {
  fwd_[w_ & mask_] = (float)n;
  bwd_[w_ & mask_] = (float)f;
  w_ = (w_ + 1) & 0x3fffffff;
  if (w_ < 4096) w_ += 0;   // index is masked on every read
}

// -------------------------------------------------------------- Biquad
static void norm(Biquad& q, double a0) {
  q.b0 /= a0; q.b1 /= a0; q.b2 /= a0; q.a1 /= a0; q.a2 /= a0;
}
void Biquad::lowpass(double fs, double f, double q) {
  double w = 2 * kPi * f / fs, c = std::cos(w), al = std::sin(w) / (2 * q);
  b0 = b2 = (1 - c) / 2; b1 = 1 - c; a1 = -2 * c; a2 = 1 - al; norm(*this, 1 + al);
}
void Biquad::highpass(double fs, double f, double q) {
  double w = 2 * kPi * f / fs, c = std::cos(w), al = std::sin(w) / (2 * q);
  b0 = b2 = (1 + c) / 2; b1 = -(1 + c); a1 = -2 * c; a2 = 1 - al; norm(*this, 1 + al);
}
void Biquad::bandpass(double fs, double f, double q) {
  double w = 2 * kPi * f / fs, c = std::cos(w), al = std::sin(w) / (2 * q);
  b0 = al; b1 = 0; b2 = -al; a1 = -2 * c; a2 = 1 - al; norm(*this, 1 + al);
}

// -------------------------------------------------------------- Reverb
void Reverb::init(double fs) {
  const double ms[8] = {23.1, 29.7, 34.3, 41.9, 47.3, 53.9, 61.7, 71.3};
  for (int i = 0; i < 8; i++) line_[i].assign((size_t)(ms[i] * 0.001 * fs), 0);
}
void Reverb::run(double in, double& l, double& r) {
  double v[8], sum = 0;
  for (int i = 0; i < 8; i++) {
    double x = line_[i][pos_[i]];
    lp_[i] += 0.34 * (x - lp_[i]);
    v[i] = lp_[i];
    sum += v[i];
  }
  sum *= 0.25;
  l = r = 0;
  for (int i = 0; i < 8; i++) {
    line_[i][pos_[i]] = (float)(in + (v[i] - sum) * 0.80);
    if (++pos_[i] >= (int)line_[i].size()) pos_[i] = 0;
    (i & 1 ? r : l) += (i & 2 ? -v[i] : v[i]);
  }
}

// -------------------------------------------------------------- Engine
Engine::Engine() {
  auto area = [](double d) { return kPi / 4 * d * d; };
  // Tuned-length extractors, three into one twice, then a single system.
  const double pl[6] = {0.79, 0.755, 0.735, 0.735, 0.765, 0.80};
  for (int i = 0; i < kCyl; i++) {
    prim_[i].init(fs_, pl[i], area(0.0415), 0.55, 0.975, 11000);
    runner_[i].init(fs_, 0.27, area(0.045), 0.10, 0.996, 9000);
    horn_[i].init(fs_, 0.15, area(0.050), 0.0, 0.995, 14000);
    c_[i].V = kVc + kAp * pistonFromTdc((theta_ - kFireAt[i]) * kDeg);
    c_[i].m = kPatm * c_[i].V / (kR * 300);
    c_[i].E = c_[i].m * kCv * 300;
    c_[i].burnt = 0;
    c_[i].portEx = c_[i].portIn = c_[i].thr = kPatm;
    c_[i].trim = 1 + 0.035 * gauss();
    c_[i].tick = 0.7 + 0.6 * std::fabs(noise());
    c_[i].air = 1 + 0.13 * gauss();                 // three Webers never sync perfectly
  }
  if (k245) {
    // Cast-iron manifold: every cylinder is a different distance from the one outlet,
    // which is where the standard engine's uneven burble comes from.
    const double log[6] = {0.46, 0.35, 0.25, 0.15, 0.17, 0.28}, arm[6] = {0.36, 0.28, 0.20, 0.20, 0.28, 0.36};
    for (int i = 0; i < kCyl; i++) {
      prim_[i].init(fs_, log[i], area(0.040), 0.50, 0.955, 7500);
      runner_[i].init(fs_, arm[i], area(0.040), 0.10, 0.992, 7000);
      c_[i].trim = 1 + 0.05 * (c_[i].trim - 1) / 0.035;       // one carburettor feeds the end cylinders less evenly
      c_[i].tick *= 0.62;                                       // hydraulic lifters take up the slack
    }
    horn_[0].init(fs_, 0.09, area(0.0516), 0.0, 0.99, 9000);
    coll_[0].init(fs_, 0.34, area(0.0475), 0.40, 0.975, 7000);
    main_.init(fs_, 1.15, area(0.0475), 0.30, 0.96, 5000);
    box1_.init(fs_, 0.44, area(0.135), 0.0, 0.86, 1900);
    mid_.init(fs_, 0.30, area(0.044), 0.1, 0.96, 4500);
    box2_.init(fs_, 0.26, area(0.110), 0.0, 0.84, 1700);
    tail_.init(fs_, 0.95, area(0.043), 0.12, 0.97, 6500);
  } else if (kMgb) {
    // Iron manifold: 1 and 4 share one downpipe, 2 and 3 the other. The inlets are paired: 1 with 2, 3 with 4.
    const double lg[4] = {0.30, 0.15, 0.15, 0.32};
    for (int i = 0; i < kCyl; i++) {
      prim_[i].init(fs_, lg[i], area(0.034), 0.50, 0.96, 8000);
      runner_[i].init(fs_, 0.19, area(0.034), 0.10, 0.992, 7500);
      c_[i].tick *= 1.15;                                       // solid tappets, 15 thou of clearance
    }
    for (int k = 0; k < 2; k++) {
      horn_[k].init(fs_, 0.09, area(0.038), 0.0, 0.99, 10000);
      coll_[k].init(fs_, k ? 0.56 : 0.60, area(0.036), 0.42, 0.975, 7500);
    }
    main_.init(fs_, 1.35, area(0.041), 0.32, 0.965, 5600);
    box1_.init(fs_, 0.40, area(0.105), 0.0, 0.88, 2300);
    mid_.init(fs_, 0.75, area(0.041), 0.12, 0.965, 5200);
    box2_.init(fs_, 0.38, area(0.110), 0.0, 0.87, 2200);
    tail_.init(fs_, 0.42, area(0.040), 0.12, 0.975, 7500);
  } else if (kClk) {
    // Thin-wall manifolds, a catalytic converter each side, one centre box and one big rear box.
    for (int i = 0; i < kCyl; i++) {
      prim_[i].init(fs_, 0.20 + 0.085 * (2 - i % 3), area(0.038), 0.45, 0.965, 7500);
      runner_[i].init(fs_, 0.56, area(0.042), 0.08, 0.94, 5200);
      c_[i].tick *= 0.30;                                       // roller rockers, hydraulic
      c_[i].trim = 1 + 0.4 * (c_[i].trim - 1);                  // injection keeps them even
    }
    horn_[0].init(fs_, 0.30, area(0.070), 0.0, 0.985, 5000);
    coll_[0].init(fs_, 0.80, area(0.055), 0.25, 0.90, 2600);
    coll_[1].init(fs_, 0.72, area(0.055), 0.25, 0.90, 2600);
    main_.init(fs_, 0.55, area(0.062), 0.20, 0.96, 4500);
    box1_.init(fs_, 0.50, area(0.150), 0.0, 0.84, 1500);
    mid_.init(fs_, 1.10, area(0.058), 0.1, 0.95, 3600);
    box2_.init(fs_, 0.60, area(0.180), 0.0, 0.80, 1200);
    tail_.init(fs_, 0.35, area(0.056), 0.1, 0.97, 6000);
  } else if (kBa) {
    // Cast manifold in two halves, front three and back three, meeting at one outlet; then the catalytic
    // converter, a middle box and the back muffler, a wagon's length away.
    const double lg[6] = {0.36, 0.27, 0.19, 0.17, 0.22, 0.30};
    for (int i = 0; i < kCyl; i++) {
      prim_[i].init(fs_, lg[i], area(0.040), 0.48, 0.962, 7800);
      runner_[i].init(fs_, 0.60, area(0.0402), 0.08, 0.96, 5600);
      c_[i].tick *= 0.34;                                       // roller followers on hydraulic adjusters
      c_[i].trim = 1 + 0.5 * (c_[i].trim - 1);
    }
    horn_[0].init(fs_, 0.34, area(0.075), 0.0, 0.985, 5000);
    coll_[0].init(fs_, 0.42, area(0.050), 0.35, 0.94, 5000);
    coll_[1].init(fs_, 0.14, area(0.050), 0.35, 0.94, 5000);
    main_.init(fs_, 0.95, area(0.058), 0.28, 0.93, 3400);
    box1_.init(fs_, 0.42, area(0.130), 0.0, 0.86, 1900);
    mid_.init(fs_, 1.60, area(0.054), 0.12, 0.96, 4400);
    box2_.init(fs_, 0.55, area(0.165), 0.0, 0.83, 1500);
    tail_.init(fs_, 0.55, area(0.052), 0.12, 0.975, 6500);
  } else {
  coll_[0].init(fs_, 0.68, area(0.057), 0.45, 0.98, 9000);
  coll_[1].init(fs_, 0.55, area(0.057), 0.45, 0.98, 9000);
  main_.init(fs_, 1.05, area(0.060), 0.35, 0.97, 7000);
  box1_.init(fs_, 0.36, area(0.128), 0.0, 0.90, 2600);
  mid_.init(fs_, 0.21, area(0.052), 0.1, 0.97, 6000);
  box2_.init(fs_, 0.23, area(0.118), 0.0, 0.88, 2400);
  tail_.init(fs_, 0.62, area(0.054), 0.15, 0.98, 9000);
  }
  if (!k265) idle_ = per(0.0045, 0.0045, 0.018, 0.045, 0.04);

  const double bf[4] = {per(410., 410., 470., 620., 380.), per(940., 940., 1090., 1450., 900.), per(1720., 1720., 1950., 2500., 1650.), per(2950., 2950., 3200., 3900., 3000.)}, bq[4] = {3, 5, 6, 6};
  for (int i = 0; i < 4; i++) block_[i].bandpass(fs_, bf[i], bq[i]);
  const double tf[3] = {2350, 3900, 6100};
  for (int i = 0; i < 3; i++) tap_[i].bandpass(fs_, tf[i], 13);
  fanF_.bandpass(fs_, 420, 0.7);
  chainF_.bandpass(fs_, 2600, 1.2);
  startF_[0].bandpass(fs_, 900, 1.5);
  startF_[1].bandpass(fs_, 2300, 3);
  air_[0].bandpass(fs_, 1900, 0.8);
  air_[1].bandpass(fs_, 1300, 0.7);
  for (auto& d : decim_) { d[0].lowpass(fs_, 17500, 0.54); d[1].lowpass(fs_, 17500, 1.31); }
  dcEx_.highpass(fs_, 24, 0.7);
  dcIn_.highpass(fs_, 34, 0.7);
  tone_[0].lowpass(fs_, 5200, 0.55);
  tone_[1].lowpass(fs_, 4200, 0.55);
  tone_[2].lowpass(fs_, 9000, 0.6);
  verb_.init(48000);
}

double Engine::noise() {
  rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
  return (double)(int32_t)rng_ / 2147483648.0;
}
double Engine::gauss() { return (noise() + noise() + noise()) ; }

void Engine::runScripts(double dt) {
  int want = ctl.mode.load(std::memory_order_relaxed);
  if (want != mode_) {
    mode_ = want; t_ = 0; phase_ = 0; dynoI_ = 0; v_ = 0; dist_ = 0; gear_ = 0;
    clutch_ = 0; load_ = 0; scriptPedal_ = -1;
    if (want == (int)Mode::Dyno) {
      dynoSum_.fill(0); dynoN_.fill(0);
      for (auto& d : tel.dynoNm) d = 0;
      tel.dynoSerial++;
      dynoTarget_ = kDynoFrom;
    }
    if (want == (int)Mode::Gears) { tel.zeroTo100 = 0; tel.quarter = 0; tel.quarterKmh = 0; }
  }
  load_ = 0;
  t_ += dt;
  double rpm = omega_ * 30 / kPi;

  if (mode_ == (int)Mode::Dyno) {
    // An absorber holds the speed, then lets it climb at full throttle.
    if (phase_ == 0) {
      scriptPedal_ = clamp(t_ * 0.9, 0.15, 1);
      if (t_ > 2.4) { phase_ = 1; t_ = 0; }
    } else if (phase_ == 1) {
      scriptPedal_ = 1;
      dynoTarget_ += dt * 330;
      if (dynoTarget_ > kDynoTo) { phase_ = 2; t_ = 0; }
    } else {
      scriptPedal_ = 0;
      if (t_ > 0.15) { ctl.mode = 0; }
    }
    if (phase_ < 2) {
      double e = omega_ - dynoTarget_ * kPi / 30;
      dynoI_ = clamp(dynoI_ + e * dt * 60, 0, 700);
      load_ = clamp(dynoI_ + e * 9, 0, 1100);
    }
  } else if (mode_ == (int)Mode::Gears) {
    // Borg-Warner four-speed, 3.5 diff, about 1450 kg with a driver.
    // 245: the same gearbox in a 1,370 kg sedan plus driver, on the manual's 3.23 axle.
    // MGB: four-speed, 3.909 axle, 1,088 kg plus driver and fuel. CLK: five-speed automatic, 3.46 axle, about 1,740 kg aboard.
    // BA wagon: Ford's 2003 sheet gives the four-speed automatic's ratios, the 3.23 axle and 1,684 kg; plus gas and a driver.
    const double ratio[6] = {0, per(2.83, 2.83, 3.44, 3.95, 2.50), per(1.84, 1.84, 2.167, 2.42, 1.49), per(1.32, 1.32, 1.382, 1.49, 1.00), kBa ? 0.68 : 1.00, 0.83};
    const double diff = per(3.5, 3.23, 3.909, 3.46, 3.23), r = per(0.315, 0.315, 0.305, 0.316, 0.322), mass = per(1450, 1450, 1190, 1740, 1820);
    const double launch = per(3400, 2300, 3000, 1900, 1700), bog = per(5150, 3900, 4300, 3300, 2700), shift = per(5800, 4700, 5500, 5900, 5250);
    const int top = kClk ? 5 : 4;
    double G = gear_ ? ratio[gear_] * diff : 1;
    if (phase_ == 0) {                         // bring the revs up
      scriptPedal_ = clamp((launch - rpm) * 0.0006 + 0.05, 0, 0.35); gear_ = 1; clutch_ = 0;
      if (t_ > 1.4) { phase_ = 1; t_ = 0; }
    } else if (phase_ == 1) {                  // launch and pull
      scriptPedal_ = clamp(0.30 + t_ * 0.9, 0, 1);
      if (gear_ == 1 && std::fabs(omega_ - v_ / r * G) > 6)      // feather it while the tyres hook up
        scriptPedal_ = std::min(scriptPedal_, clamp((bog - rpm) * 0.0011 + 0.45, 0.22, 1));
      if (gear_ > 1) scriptPedal_ = clamp(t_ * 9, 0, 1);
      clutch_ = clamp(clutch_ + dt * (gear_ == 1 ? 1.5 : 7.0), 0, 1);
      bool gripped = clutch_ >= 1 && std::fabs(omega_ - v_ / r * G) < 6;
      if (rpm > shift && gripped && gear_ < top) { phase_ = 2; t_ = 0; }
      if (dist_ > 440 && gear_ >= 3) { phase_ = 3; t_ = 0; }
    } else if (phase_ == 2) {                  // change up
      scriptPedal_ = 0; clutch_ = 0;
      if (kModern) { scriptPedal_ = 0.35; clutch_ = 0.25; }       // the automatic eases off but never lets go
      if (t_ > per(0.26, 0.26, 0.38, 0.20, 0.28)) { gear_++; phase_ = 1; t_ = 0; }
    } else if (phase_ == 3) {                  // back off, let it crackle
      scriptPedal_ = 0;
      if (t_ > 3.6) { phase_ = 4; t_ = 0; clutch_ = 0; }
    } else {                                   // heel-and-toe down to idle
      clutch_ = 0;
      scriptPedal_ = t_ < 0.22 ? 0.5 : 0;
      v_ *= std::exp(-dt * 1.4);
      if (t_ > 2.6) ctl.mode = 0;
    }
    double tc = clamp((omega_ - v_ / r * G) * 60, -760, 760) * clutch_;
    double F = clamp(tc * G / r * 0.9, -8200, 8200);
    tc = F * r / (G * 0.9);
    load_ = tc;
    double drag = 0.5 * 1.2 * 0.95 * v_ * v_ + 210;
    if (phase_ < 4) v_ = std::max(0.0, v_ + (F - (v_ > 0.05 ? drag : 0)) / (mass * 1.05) * dt);
    if (phase_ >= 1 && phase_ < 3) {
      static thread_local double clock = 0;
      if (phase_ == 1 && gear_ == 1 && dist_ == 0) clock = 0;
      clock += dt;
      dist_ += v_ * dt + 1e-9;
      if (tel.zeroTo100 == 0 && v_ > 27.78) tel.zeroTo100 = (float)clock;
      if (tel.quarter == 0 && dist_ > 402.3) { tel.quarter = (float)clock; tel.quarterKmh = (float)(v_ * 3.6); }
    }
  } else {
    scriptPedal_ = -1;
  }
}

Engine::Out Engine::step() {
  const double dt = dt_;
  runScripts(dt);
  double rpm = omega_ * 30 / kPi;
  rpmS_ += (rpm - rpmS_) * dt * 14;

  bool ign = ctl.ignition.load(std::memory_order_relaxed);
  bool starter = ctl.starter.load(std::memory_order_relaxed);
  double want = scriptPedal_ >= 0 ? scriptPedal_ : ctl.pedal.load(std::memory_order_relaxed);
  pedal_ += (want - pedal_) * dt * 26;

  // Idle: the throttle stops let a little air past, trimmed slowly like a tuner would.
  if (ign && pedal_ < 0.03 && rpmS_ > 250 && rpmS_ < per(1300, 2600, 1150, 1000, 1100) && mode_ == 0)
    idle_ = clamp(idle_ + (kIdleRpm - rpmS_) * dt * kIdleTrim, kIdleLo, kIdleHi);
  double plate = std::pow(clamp(pedal_, 0, 1), per(1.9, 1.9, 2.3, 2.6));
  double open = clamp(idle_ + (1 - idle_) * plate, 0, 1);
  if (kMgb || kModern) {
    // Catch it as the revs come back down, before it can stall: idle valve on the CLK, a well-set carburettor on the MGB.
    if (rpm > 250) open = clamp(open + clamp((kIdleRpm + 60 - rpm) * (kMgb ? 4e-4 : 3e-4), -0.3 * idle_, 0.06), 0, 1);
  }
  const double throatA = kPi / 4 * 0.045 * 0.045 * 0.90;

  // Extractor gas temperature follows the load.
  double exWant = 560 + 520 * clamp(open * 1.6, 0, 1) + 0.03 * std::max(0.0, rpmS_ - 900);
  if (omega_ < 5) exWant = 330;
  exK_ += (exWant - exK_) * dt * 1.4;
  static thread_local int gasTick = 0;
  if ((gasTick++ & 63) == 0) {
    for (auto& p : prim_) p.setGas(exK_);
    for (int b = 0; b < kBanks; b++) coll_[b].setGas(exK_ * 0.93);
    main_.setGas(exK_ * 0.82); box1_.setGas(exK_ * 0.75); mid_.setGas(exK_ * 0.72);
    box2_.setGas(exK_ * 0.68); tail_.setGas(exK_ * 0.64);
  }

  for (auto& p : prim_) p.read();
  for (auto& p : runner_) p.read();
  for (int k = 0; k < kCarbs; k++) horn_[k].read();
  for (int b = 0; b < kBanks; b++) coll_[b].read();

  if (kBa) {
    // Both cams slide back together: forward for idle and low-down pull, later as the revs climb, latest when cruising.
    double full = 26 * smooth(2400, 5200, rpmS_), light = 38 * smooth(900, 1700, rpmS_) * (1 - smooth(4200, 5600, rpmS_));
    double want = omega_ < 40 ? 0 : lerpd(std::max(light, full), full, smooth(0.10, 0.55, pedal_));
    if (pedal_ < 0.03 && rpmS_ < 1200) want = 0;
    vctNow_ += (want - vctNow_) * dt * 9;
    vct.store(vctNow_, std::memory_order_relaxed);
  }
  double adv = kMgb || kModern ? 6.0 + (30 - 6.0) * smooth(900, 2900, rpmS_) : k245 ? 2 + 26 * smooth(900, 2300, rpmS_) : 12 + 16 * smooth(900, 3000, rpmS_);
  if (pedal_ < 0.03 && mode_ == 0) adv += clamp((kIdleRpm - rpm) * 0.045, per(-9., -9., -20., -20.), 9);
  if (rpm < 400) adv = 4;
  if (rpm > kCutRpm) cut_ = 0.05;
  cut_ -= dt;

  double torque = 0, mechHit = 0, tick = 0, intake = 0;
  double plenumIn[2]{};                                 // 245: kg/s drawn out of the shared manifold
  double primIn[kCyl], sp = std::fabs(omega_) * kStroke / kPi;

  for (int i = 0; i < kCyl; i++) {
    Cyl& c = c_[i];
    double ang = theta_ - kFireAt[i];
    double cyc = wrap720(ang);
    double rad = ang * kDeg, s = std::sin(rad), co = std::cos(rad);
    double root = std::sqrt(kRod * kRod - kCrankR * kCrankR * s * s);
    double V = kVc + kAp * (kCrankR * (1 - co) + kRod - root);
    double dVda = kAp * (kCrankR * s + kCrankR * kCrankR * s * co / root);
    double dV = dVda * omega_ * dt;

    // valves
    double li = valveLift(cyc, true), le = valveLift(cyc, false);
    if (li <= 0 && c.liftIn > 0) tick += c.tick;
    if (le <= 0 && c.liftEx > 0) tick += c.tick * 0.9;
    if (li > 0 && c.liftIn <= 0) tick -= c.tick * 0.35;
    if (le > 0 && c.liftEx <= 0) tick -= c.tick * 0.45;
    c.liftIn = li; c.liftEx = le;
    double aIn = std::min(kPi * kInD * li, 0.80 * kPi / 4 * kInD * kInD) * kFlowIn * kInValves;
    double aEx = std::min(kPi * kExD * le, 0.84 * kPi / 4 * kExD * kExD) * kFlowEx * kExValves;

    double xb = clamp(c.burnt / std::max(c.m, 1e-9), 0, 1);

    // exhaust valve into the extractor pipe
    Pipe& pe = prim_[i];
    double back = kPatm + 2 * pe.atNear;
    double zr = pe.Z / pe.rho, mEx;
    double D = c.P - back;
    if (D >= 0) mEx = orifice(c.P, c.T, clamp(c.portEx, 2e4, c.P), D, zr, aEx);
    else mEx = -orifice(std::max(back, 3e4), exK_, c.P, -D, zr, aEx);
    double Uex = mEx / pe.rho;
    double hiss = noise();
    nEx_ += 0.10 * (hiss - nEx_); nEx2_ += 0.10 * (nEx_ - nEx2_);
    primIn[i] = pe.atNear + pe.Z * Uex * (1 + 0.42 * nEx2_);
    c.portEx = back + pe.Z * Uex;

    // intake valve from the Weber's runner
    Pipe& pr = runner_[i];
    double rp = std::max(kPatm + 2 * pr.atNear, per(1.5e4, 1.5e4, 2e3, 2e3));
    double zi = pr.Z / pr.rho, mIn;
    D = rp - c.P;
    if (D >= 0) mIn = orifice(rp, kTair + 25, clamp(c.P, 1e4, rp), D, zi, aIn);
    else mIn = -orifice(c.P, c.T, clamp(c.portIn, 1e4, c.P), -D, zi, aIn * 0.85);
    c.portIn = rp - pr.Z * mIn / pr.rho;
    double runIn = pr.atNear - pr.Z * mIn / pr.rho;

    if (!k265) {
      // the runner's far end opens into the manifold under the carburettor
      double back2 = plenum_[carbOf(i)] - pr.atFar;
      plenumIn[carbOf(i)] += (back2 - pr.atFar) / pr.Z * pr.rho;
      pr.write(runIn, back2);
    } else {
    // throttle plate between runner and trumpet
    Pipe& ph = horn_[i];
    double cda = throatA * clamp(idle_ * c.air + (1 - idle_) * plate, 0, 1);
    double pO = kPatm + 2 * ph.atFar * 0 + 2 * ph.atNear, pI = std::max(kPatm + 2 * pr.atFar, 1.5e4);
    double z2 = (pr.Z + ph.Z) / pr.rho, mT;
    if (pO >= pI) mT = orifice(pO, kTair, clamp(c.thr, 1e4, pO), pO - pI, z2, cda);
    else mT = -orifice(pI, kTair, clamp(pO, 1e4, pI), pI - pO, z2, cda);
    double Ut = mT / pr.rho;
    c.thr = pI + pr.Z * Ut;
    double hs = noise();
    nIn_ += 0.09 * (hs - nIn_); nIn2_ += 0.09 * (nIn_ - nIn2_);
    pr.write(runIn, pr.atFar + pr.Z * Ut);
    double hornNear = ph.atNear - ph.Z * Ut * (1 + (0.16 + 1.5 * (1 - smooth(0, 0.10, open))) * nIn2_);
    // trumpet mouth
    double& hl = hornLp_[i];
    hl += 0.20 * (ph.atFar - hl);
    double refl = -0.96 * hl;
    double Uh = (ph.atFar - refl) / ph.Z;
    static const double near[6] = {1.28, 1.14, 1.04, 0.95, 0.84, 0.75};
    intake += near[i] * (Uh - lastH_[i]) * fs_;
    lastH_[i] = Uh;
    ph.write(hornNear, refl);
    }

    // spark
    double prevCyc = wrap720(cyc - omega_ * dt / kDeg);
    double sparkAt = 720 - adv;
    if (omega_ > 1 && prevCyc < sparkAt && cyc >= sparkAt && !c.burning) {
      double fresh = std::max(0.0, c.m - c.burnt);
      bool fire = ign && cut_ <= 0 && spinUp_ > 0.35;
      if (kModern && pedal_ < 0.02 && rpmS_ > 1500) fire = false;         // fuel shuts off when you lift
      if (spinUp_ < 1.0 && noise() > spinUp_ * 1.6 - 0.8) fire = false;
      double res = xb;
      double good = 1 - smooth(0.30, 0.74, res + 0.085 * gauss());
      double richness = 1 + 0.03 * gauss();
      if (fire && good > 0.06) {
        c.burning = true;
        c.spark = sparkAt;
        c.dur = 50 + 62 * res + 7 * gauss();
        c.q = fresh * kHeat * good * richness * c.trim;
        c.qDone = 0;
        c.raw = fresh * (1 - good);
      } else {
        c.raw = fresh;
      }
    }
    double heat = 0;
    if (c.burning) {
      double x = cyc >= c.spark ? cyc - c.spark : cyc + 720 - c.spark;
      x /= c.dur;
      double f = x >= 1.25 ? 1 : 1 - std::exp(-5 * x * x * x);
      heat = c.q * f - c.qDone;
      c.qDone = c.q * f;
      if (x >= 1.25) { c.burning = false; c.burnt = c.m - c.raw; }
    }
    // heat lost to iron
    double h = 140 * std::pow(clamp(c.P * 1e-5, 0.1, 120), 0.8) * std::pow(clamp(c.T, 250, 3500), -0.53) *
               std::pow(2.28 * sp + 0.6, 0.8);
    double Aw = 2 * kAp + kPi * kBore * (V - kVc) / kAp + kPi * kBore * 0.01;
    double qw = h * Aw * (c.T - 430) * dt;

    // gas exchange bookkeeping
    double dmIn = mIn * dt, dmEx = mEx * dt;
    double eIn = dmIn >= 0 ? kCp * (kTair + 25) : kCp * c.T;
    double eEx = dmEx >= 0 ? kCp * c.T : kCp * exK_;
    if (dmIn < 0) { c.burnt += dmIn * xb; c.runnerBurnt -= dmIn * xb; }
    else {
      double take = std::min(c.runnerBurnt, dmIn * 0.85);
      c.burnt += take; c.runnerBurnt -= take;
    }
    c.burnt -= dmEx * (dmEx > 0 ? xb : 1);
    c.E += -c.P * dV + dmIn * eIn - dmEx * eEx + heat - qw;
    c.m = std::max(c.m + dmIn - dmEx, 2e-6);
    c.burnt = clamp(c.burnt, 0, c.m);
    c.V = V;
    c.T = clamp(c.E / (c.m * kCv), 180, 4200);
    c.E = c.m * kCv * c.T;
    c.P = c.m * kR * c.T / V;
    torque += (c.P - kPatm) * dVda;
    mechHit += c.P - lastP_[i];
    lastP_[i] = c.P;

    // unburnt mixture that reaches hot pipes on the overrun
    if (dmEx > 0 && c.raw > 0 && xb < 0.9 && !kModern) popBank_[bankOf(i)] += dmEx * (1 - xb);
  }

  if (!k265) {
    // ---- carburettor (or throttle body): air cleaner snorkel, throat, throttles, manifold
    static const double snD = per(0.054, 0.054, 0.036, 0.080, 0.078);
    const double canV = per(0.0055, 0.0055, 0.0022, 0.0120, 0.0110), plenV = per(0.0019, 0.0019, 0.00050, 0.0045, 0.0060), snA = kPi / 4 * snD * snD, snL = per(0.17, 0.17, 0.12, 0.40);
    if (kMgb) {                                          // the balance pipe across the two manifolds
      balance_ += ((plenum_[0] - plenum_[1]) - 9000 * balance_) * dt * (kPi / 4 * 0.016 * 0.016 / 0.17);
      plenumIn[0] += balance_; plenumIn[1] -= balance_;
    }
    if (!k245) {
      for (int k = 0; k < kCarbs; k++) vac_[k] += (plenum_[k] - vac_[k]) * dt * 60;
      for (int i = 0; i < kCyl; i++) runner_[i].dc = 0.5 * vac_[carbOf(i)];
    }
    for (int k = 0; k < kCarbs; k++) {
      Pipe& ph = horn_[k];
      double canBack = canP_[k] - ph.atFar, Ucan = (ph.atFar - canBack) / ph.Z;      // out of the throat into the can
      double cda = kThroatA * open;
      double pO = kPatm + 2 * ph.atNear, pI = kPatm + plenum_[k], mT;
      double z2 = ph.Z / ph.rho;
      if (pO >= pI) mT = orifice(pO, kTair, clamp(carbThr_[k], 1e4, pO), pO - pI, z2, cda);
      else mT = -orifice(pI, kTair, clamp(pO, 1e4, pI), pI - pO, z2, cda);
      carbThr_[k] = pI;
      double Ut = mT / ph.rho, hs = noise();
      nIn_ += 0.09 * (hs - nIn_); nIn2_ += 0.09 * (nIn_ - nIn2_);
      ph.write(ph.atNear - ph.Z * Ut * (1 + (0.10 + 1.1 * (1 - smooth(0, 0.10, open))) * nIn2_), canBack);
      plenum_[k] = std::max(plenum_[k] + kGam * kR * (kTair + 15) / plenV * (mT - plenumIn[k]) * dt, per(-8.6e4, -8.6e4, -9.9e4, -9.9e4));
      // The can and snorkel ring like a bottle, which gives the standard car its moan.
      canP_[k] += kGam * kPatm / canV * (Ucan - snorkel_[k]) * dt;
      snorkel_[k] += (canP_[k] - 0.5 * 1.18 * 1.6 * snorkel_[k] * std::fabs(snorkel_[k]) / (snA * snA) - per(5200., 5200., 9000., 2600.) * snorkel_[k]) * snA / (1.18 * snL) * dt;
      intake += per(2.6, 2.6, 2.2, 1.2, 1.7) * (snorkel_[k] - lastSnork_[k]) * fs_ + 0.20 * Ucan * nIn2_ * 9000;
      lastSnork_[k] = snorkel_[k];
    }
    if (kModern) {
      // Flaps in the intake manifold: long runners for pulling power, short ones for revs.
      double wantL = rpmS_ > per(0, 0, 0, 4600, 3900) && open > 0.3 ? per(0., 0., 0., 0.40, 0.50) : per(0., 0., 0., 0.43, 0.60);
      runLen_ += (wantL - runLen_) * dt * 9;
      static thread_local int tk = 0;
      if ((tk++ & 31) == 0) for (auto& p : runner_) p.setLength(runLen_);
    }
  }

  // ---- extractors: three pipes into one, twice (or all six into the 245's iron manifold)
  double ends[3] = {0, 0, 0};
  bool openP = ctl.openPipes.load(std::memory_order_relaxed);
  double collIn[2]{}, collBack[2]{};
  for (int b = 0; b < kBanks; b++) {
    double pop = 0;
    popBank_[b] *= 1 - dt * 2.2;
    bool overrun = pedal_ < 0.12 && rpmS_ > 1700;
    if (overrun && popBank_[b] > 2.5e-5 && noise() > 1 - popBank_[b] * 0.55) {
      popEnv_[b] = (openP ? 34000 : 24000) * (0.35 + 0.65 * std::fabs(noise())) * clamp(popBank_[b] / 2e-4, 0.25, 1);
      popBank_[b] *= 0.2;
    }
    popEnv_[b] *= 1 - dt * 1500;
    pop = popEnv_[b] * (0.75 + 0.5 * noise());
    double yp = 1 / prim_[0].Z, yc = 1 / coll_[b].Z, num = yc * coll_[b].atNear;
    for (int k = 0; k < kPerBank; k++) num += yp * prim_[member(b, k)].atFar;
    double p = 2 * num / (kPerBank * yp + yc);
    for (int k = 0; k < kPerBank; k++) prim_[member(b, k)].write(primIn[member(b, k)], (p - prim_[member(b, k)].atFar) * 0.98);
    collIn[b] = p - coll_[b].atNear + pop;
  }

  auto mouth = [&](int n, Pipe& p, double lpA) {
    endLp_[n] += lpA * (p.atFar - endLp_[n]);
    double r = -0.97 * endLp_[n];
    double U = (p.atFar - r) / p.Z;
    jet_[n] += 0.14 * (noise() - jet_[n]);                 // turbulence at the tip
    jet2_[n] += 0.14 * (jet_[n] - jet2_[n]);
    double jet = jet2_[n] * U * std::fabs(U);
    double e = (U - lastU_[n]) * fs_;
    lastU_[n] = U;
    ends[n] = e + jet * 5200;
    return r;
  };

  if (openP) {
    for (int b = 0; b < kBanks; b++) collBack[b] = mouth(b, coll_[b], 0.17);
  } else {
    main_.read(); box1_.read(); mid_.read(); box2_.read(); tail_.read();
    double yc = 1 / coll_[0].Z, ym = 1 / main_.Z;
    double p = 2 * (yc * (kBanks == 1 ? coll_[0].atFar : coll_[0].atFar + coll_[1].atFar) + ym * main_.atNear) / (kBanks * yc + ym);
    for (int b = 0; b < kBanks; b++) collBack[b] = p - coll_[b].atFar;
    double mainIn = p - main_.atNear;
    auto join = [](Pipe& a, Pipe& b, double& toA, double& toB) {
      double ya = 1 / a.Z, yb = 1 / b.Z;
      double q = 2 * (ya * a.atFar + yb * b.atNear) / (ya + yb);
      toA = q - a.atFar; toB = q - b.atNear;
    };
    double a1, b1, a2, b2, a3, b3, a4, b4;
    join(main_, box1_, a1, b1); join(box1_, mid_, a2, b2);
    join(mid_, box2_, a3, b3); join(box2_, tail_, a4, b4);
    double tb = mouth(2, tail_, 0.19);
    main_.write(mainIn, a1); box1_.write(b1, a2); mid_.write(b2, a3);
    box2_.write(b3, a4); tail_.write(b4, tb);
  }
  for (int b = 0; b < kBanks; b++) coll_[b].write(collIn[b], collBack[b]);

  // ---- crank
  double fmep = 0.42e5 + 0.085e5 * sp + per(0.0011e5, 0.0024e5, 0.0011e5, 0.0036e5, 526.) * sp * sp;
  double fric = fmep * kVd * kCyl / (4 * kPi) + per(6, 6, 9, 13, 14);
  if (std::fabs(omega_) < 12) fric *= 1 + 0.6 * (1 - std::fabs(omega_) / 12);
  double startT = 0;
  if (starter) startT = per(330, 330, 190, 240, 340) * clamp(1 - omega_ / 27.0, 0, 1);
  double net = torque + startT - load_;
  if (std::fabs(omega_) < 0.35 && std::fabs(net) < fric) omega_ *= 0.995;
  else {
    double sgn = omega_ > 0 ? 1 : omega_ < 0 ? -1 : (net > 0 ? 1 : -1);
    omega_ += (net - sgn * fric) / kInertia * dt;
  }
  if (!std::isfinite(omega_)) omega_ = 0;
  theta_ = wrap720(theta_ + omega_ * dt / kDeg);
  if (starter && ign && rpm > 120) spinUp_ += dt * 1.1;
  if (rpm > 550) spinUp_ = std::max(spinUp_, 1.5);
  if (rpm < 60 && !starter) spinUp_ = 0;

  torqueAcc_ += (torque - fric) * std::fabs(omega_) * dt;
  angleAcc_ += std::fabs(omega_) * dt;
  if (angleAcc_ >= 4 * kPi) {
    double t = torqueAcc_ / angleAcc_;
    torqueAvg_ += 0.45 * (t - torqueAvg_);
    if (mode_ == (int)Mode::Dyno && phase_ == 1 && t_ > 0.4) {
      int b = (int)(rpmS_ / 100 + 0.5);
      if (b >= 0 && b < kDynoBins) {
        dynoSum_[b] += t; dynoN_[b]++;
        tel.dynoNm[b] = (float)(dynoSum_[b] / dynoN_[b]);
      }
    }
    torqueAcc_ = angleAcc_ = 0;
  }
  if (rpm < 100) torqueAvg_ *= 1 - dt * 5;

  // ---- things you hear from the block itself
  double w = clamp(std::fabs(rpm) / 6000, 0, 1.2), mech = 0;
  double k = mechHit * 1.7e-5;
  mech += block_[0].run(k) * 1.6 + block_[1].run(k) * 1.2 + block_[2].run(k) * 1.0 + block_[3].run(k) * 0.7;
  double hit = tick * (0.75 + 3.4 * w);
  mech += (tap_[0].run(hit) * 1.2 + tap_[1].run(hit) + tap_[2].run(hit) * 0.6) * 1.5;
  double n1 = noise(), blade = 0.65 + 0.35 * std::sin(theta_ * kDeg * per(4, 4, 7, 5) * 1.1);
  mech += fanF_.run(n1) * blade * w * w * per(1.9, 1.9, 1.5, 0.35, 0.40);  // the CLK and the Falcon have electric fans; this is just the belts
  mech += chainF_.run(noise()) * w * per(0.10, 0.10, 0.10, 0.07) * (0.6 + 0.4 * std::sin(theta_ * kDeg * 21));
  altPhase_ += std::fabs(omega_) * 2.3 * 6 * dt;
  mech += std::sin(altPhase_) * 0.012 * smooth(0.1, 0.5, w);
  startAmt_ += ((starter ? 1.0 : 0.0) - startAmt_) * dt * 40;
  if (startAmt_ > 0.001) {
    startPhase_ += (std::fabs(omega_) * 21.2 + 90) * dt * 1.0;
    double ph = std::fmod(startPhase_, 2 * kPi) / (2 * kPi);
    double saw = 2 * ph - 1, saw2 = 2 * std::fmod(ph * 3.0 + 0.3, 1.0) - 1;
    double x = saw * 0.7 + saw2 * 0.45 + noise() * 0.25;
    double strain = 0.55 + 0.45 * clamp(1.6 - omega_ / 18, 0, 1.4);
    mech += (startF_[0].run(x) * 0.62 + startF_[1].run(x) * 0.42) * startAmt_ * strain * 0.55;
  }

  Out o;
  // Pressure at about a metre from each mouth, in pascals.
  o.exhaust = tone_[1].run(dcEx_.run((ends[0] + ends[1] + ends[2]) * 1.2 / (4 * kPi))) * (openP ? 0.75 : 1.0);
  o.intake = tone_[0].run(dcIn_.run(intake * 1.2 / (4 * kPi)));
  o.mech = tone_[2].run(mech);
  return o;
}

void Engine::render(float* out, int frames) {
  double gi = ctl.gainIntake, ge = ctl.gainExhaust, gm = ctl.gainMech, vol = ctl.volume;
  double pi = ctl.panIntake, pe = ctl.panExhaust, pm = ctl.panMech;
  static thread_local double si = 1, se = 1, sm = 1, qi = 0, qe = 0, qm = 0, sv = 0;
  double peak = 0;
  for (int n = 0; n < frames; n++) {
    Out a = step(), b = step();
    double ch[3];
    const double x[2][3] = {{a.intake, a.exhaust, a.mech}, {b.intake, b.exhaust, b.mech}};
    for (int k = 0; k < 3; k++) {
      decim_[k][1].run(decim_[k][0].run(x[0][k]));
      ch[k] = decim_[k][1].run(decim_[k][0].run(x[1][k]));
    }
    const double g = 0.0012;
    si += g * (gi - si); se += g * (ge - se); sm += g * (gm - sm); sv += g * (vol - sv);
    qi += g * (pi - qi); qe += g * (pe - qe); qm += g * (pm - qm);
    double I = ch[0] * si * 0.011, X = ch[1] * se * 0.0165, M = ch[2] * sm * 0.115;
    auto L = [](double p) { return std::sqrt(0.5 * (1 - p)); };
    auto R = [](double p) { return std::sqrt(0.5 * (1 + p)); };
    double l = I * L(qi) + X * L(qe) + M * L(qm);
    double r = I * R(qi) + X * R(qe) + M * R(qm);
    double wl, wr;
    verb_.run((l + r) * 0.30, wl, wr);
    l += wl * 0.42; r += wr * 0.42;
    // A recordist riding the level: quiet idle comes up, full noise comes down.
    double mag = std::max(std::fabs(l), std::fabs(r));
    env_ += (mag - env_) * (mag > env_ ? 0.004 : 0.00005);
    double gain = ctl.flat ? 1.0 : 0.74 / std::pow(env_ + 0.004, 0.70);
    l *= gain; r *= gain;
    l = std::tanh(l * 0.8); r = std::tanh(r * 0.8);
    out[2 * n] = (float)(l * sv);
    out[2 * n + 1] = (float)(r * sv);
    for (auto& c : c_) peak = std::max(peak, c.P);
  }
  tel.theta = theta_; tel.omega = omega_;
  tel.rpm = (float)std::max(0.0, rpmS_);
  tel.torque = (float)torqueAvg_;
  tel.powerHp = (float)(torqueAvg_ * omega_ / 745.7);
  tel.throttle = (float)pedal_;
  tel.exhaustK = (float)exK_;
  tel.speedKmh = (float)(v_ * 3.6);
  tel.gear = mode_ == (int)Mode::Gears && phase_ < 4 ? gear_ : 0;
  tel.distance = (float)dist_;
  tel.mode = mode_;
  tel.running = rpmS_ > 450 && ctl.ignition;
  tel.peakBar = (float)(peak * 1e-5);
}

}  // namespace sim
