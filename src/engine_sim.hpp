// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// The running engine: gas flow, combustion, pipes and crank, stepped at 96 kHz.
// There are no recordings. The sound is the pressure that comes out of the
// simulated tailpipe, carburettor mouths and block.
#pragma once
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <vector>
#include "spec.hpp"

namespace sim {

constexpr double kPi = 3.14159265358979323846;
constexpr int kCyl = per(6, 6, 4, 6);
constexpr double kDeg = kPi / 180.0;

// Chrysler Australia 265: 3.91 in bore, 3.68 in stroke, fires 1-5-3-6-2-4.
// The 245 shares the stroke with a 3.76 in bore; its rod length is the manual's 5.75 in.
// MGB 18V: 80.26 x 88.9 mm, fires 1-3-4-2. Mercedes M112 E26: 89.9 x 68.2 mm, 90 degree V6, fires 1-4-3-6-2-5
// (rod length 148.5 mm is an estimate; the MGB's is 6.5 in).
// Ford Barra: 92.25 x 99.31 mm, rods 153.85 mm, fires 1-5-3-6-2-4 (Falcon workshop manual, section 303-01A).
constexpr double kBore = per(0.09931, 0.0955, 0.08026, 0.0899, 0.09225), kStroke = per(0.09347, 0.09347, 0.0889, 0.0682, 0.09931),
                 kRod = per(0.157, 0.14605, 0.1651, 0.1485, 0.15385);
constexpr int kFiringOrder[6] = {1, per(5, 5, 3, 4, 5), per(3, 3, 4, 3, 3), per(6, 6, 2, 6, 6), per(2, 2, 0, 2, 2), per(4, 4, 0, 5, 4)};
// Crank degrees after cylinder 1's firing TDC at which each cylinder fires.
constexpr double kFireAt[6] = {0, per(480., 480., 540., 480., 480.), per(240., 240., 180., 240., 240.), per(600., 600., 360., 120., 600.), per(120., 120., 0., 600., 120.), per(360., 360., 0., 360., 360.)};
constexpr double kCompression = per(10.0, 9.5, 9.0, 10.5, 10.7);

// E49-style cam: 312/319 degrees, .469/.476 in lift, 110 degree separation.
// 245 standard cam: intake opens 24 before top, closes 52 after bottom; exhaust 57 and 15; .420 in lift.
// MGB: 20-52-55-17 timing. CLK timing and lift are estimates.
// Falcon, with both cams fully forward: 27.5-48.5 and 78.5 to 2.5 before top, 11 mm lift.
constexpr double kInDur = per(312, 256, 252, 234, 256), kExDur = per(319, 252, 252, 246, 256);
constexpr double kInLift = per(0.01191, 0.01067, 0.00926, 0.0095, 0.0110), kExLift = per(0.01209, 0.01067, 0.00926, 0.0095, 0.0110);
constexpr double kInPeak = 360 + per(106., 104., 106., 104., 99.5), kExPeak = 360 - per(114., 111., 109., 112., 131.5);
// Falcon only: how many crank degrees later than fully forward both cams are running right now.
inline std::atomic<double> vct{0};

// The 265 runs two banks of extractors; the 245 has one iron manifold with one outlet.
// The MGB pairs 1 with 4 and 2 with 3; the CLK has one side of the V in each.
constexpr int kBanks = per(2, 1, 2, 2), kPerBank = kCyl / kBanks;
constexpr int bankOf(int i) { return kMgb ? (i == 1 || i == 2) : i / kPerBank; }
constexpr int member(int b, int k) { return kMgb ? (b ? 1 + k : 3 * k) : b * kPerBank + k; }
// Six throttles, or one or two carburettors (or the CLK's single throttle) feeding shared manifolds.
constexpr int kCarbs = per(6, 1, 2, 1);
constexpr int carbOf(int i) { return kMgb ? i / 2 : 0; }
// Dyno sweep and tacho limits.
constexpr double kDynoFrom = per(1500, 1100, 1100, 1200, 1100), kDynoTo = per(6150, 5150, 5850, 6150, 5650);
constexpr int kRedline = per(6000, 5000, 6000, 6000), kTachMax = per(7000, 6000, 7000, 7000);

double wrap720(double deg);
double valveLift(double cycleDeg, bool intake);       // metres
double pistonFromTdc(double crankRad);                // metres below TDC

enum class Mode : int { Free = 0, Dyno = 1, Gears = 2 };

struct Controls {
  std::atomic<float> pedal{0};
  std::atomic<bool> ignition{false};
  std::atomic<bool> starter{false};
  std::atomic<bool> openPipes{false};
  std::atomic<int> mode{0};
  std::atomic<float> volume{0.8f};
  std::atomic<bool> flat{false};              // no level riding, for measuring
  // How strongly the listener hears each source, and where from (-1..1).
  std::atomic<float> gainIntake{1}, gainExhaust{1}, gainMech{1};
  std::atomic<float> panIntake{0}, panExhaust{0}, panMech{0};
};

constexpr int kDynoBins = 64;
struct Telemetry {
  std::atomic<double> theta{0};   // crank degrees, 0..720
  std::atomic<double> omega{0};   // rad/s
  std::atomic<float> rpm{0}, torque{0}, powerHp{0}, throttle{0}, exhaustK{300};
  std::atomic<float> speedKmh{0}, zeroTo100{0}, quarter{0}, quarterKmh{0}, distance{0};
  std::atomic<int> gear{0};
  std::atomic<int> mode{0};
  std::atomic<bool> running{false};
  std::array<std::atomic<float>, kDynoBins> dynoNm{};   // index = rpm / 100
  std::atomic<int> dynoSerial{0};
  std::atomic<float> peakBar{0};
};

// Two-way wave line. Strong pressure waves travel faster than weak ones, which
// sharpens each exhaust pulse and gives the rasp under load.
class Pipe {
 public:
  void init(double fs, double length, double area, double steepen, double loss, double cutoff);
  void setGas(double kelvin);
  void setLength(double metres) { len_ = metres; base_ = len_ / c * fs_; }   // up to the length given to init
  void read();                                  // fills atFar / atNear
  void write(double intoNear, double intoFar);
  double atFar = 0, atNear = 0;
  double Z = 1, rho = 1, area = 1, c = 343;
  double dc = 0;                                // steady vacuum, which friction must not eat into

 private:
  double pull(const std::vector<float>& b, double& d, double& lp);
  std::vector<float> fwd_, bwd_;
  int mask_ = 0, w_ = 0;
  double fs_ = 96000, len_ = 1, base_ = 1, steep_ = 0, beta_ = 0, g_ = 1, a_ = 1;
  double df_ = 0, db_ = 0, lf_ = 0, lb_ = 0;
};

struct Biquad {
  double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
  void lowpass(double fs, double f, double q);
  void highpass(double fs, double f, double q);
  void bandpass(double fs, double f, double q);
  double run(double x) {
    double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

class Reverb {
 public:
  void init(double fs);
  void run(double in, double& l, double& r);
 private:
  std::array<std::vector<float>, 8> line_;
  std::array<int, 8> pos_{};
  std::array<double, 8> lp_{};
};

class Engine {
 public:
  Engine();
  void render(float* stereo, int frames);       // 48 kHz interleaved
  Controls ctl;
  Telemetry tel;

 private:
  struct Cyl {
    double m = 0, E = 0, burnt = 0;             // mass, energy, burnt mass
    double P = 101325, T = 300, V = 0;
    double spark = 0, dur = 60, q = 0, qDone = 0;
    bool burning = false;
    double portEx = 0, portIn = 0, thr = 0;     // last boundary pressures
    double runnerBurnt = 0;
    double liftIn = 0, liftEx = 0;
    double raw = 0;                             // unburnt charge going out
    double trim = 1, tick = 1, air = 1;
  };
  struct Out { double intake, exhaust, mech; };
  Out step();
  void runScripts(double dt);
  double noise();
  double gauss();

  static constexpr double fs_ = 96000, dt_ = 1.0 / fs_;
  Cyl c_[kCyl];
  Pipe prim_[kCyl], coll_[2], main_, box1_, mid_, box2_, tail_;
  Pipe runner_[kCyl], horn_[kCyl];
  double theta_ = 40, omega_ = 0, pedal_ = 0, idle_ = 0.0026, load_ = 0;
  double rpmS_ = 0, torqueAcc_ = 0, angleAcc_ = 0, torqueAvg_ = 0;
  double exK_ = 420, spinUp_ = 0;
  double endLp_[3]{}, hornLp_[kCyl]{}, lastU_[3]{}, lastH_[kCyl]{};
  double nIn_ = 0, nIn2_ = 0, nEx_ = 0, nEx2_ = 0, jet_[3]{}, jet2_[3]{};
  Biquad block_[4], tap_[3], fanF_, chainF_, startF_[2], decim_[3][2], dcEx_, dcIn_, air_[2], tone_[3];
  double lastP_[kCyl]{};
  double startPhase_ = 0, startAmt_ = 0, altPhase_ = 0;
  double popEnv_[2]{}, popBank_[2]{};
  double cut_ = 0;
  // 245 only: the shared manifold under the carburettor, and the air cleaner on top of it
  // (the MGB has two of each, joined by a balance pipe)
  double plenum_[2]{}, canP_[2]{}, snorkel_[2]{}, lastSnork_[2]{}, carbThr_[2]{101325, 101325}, balance_ = 0, runLen_ = 0.43, vac_[2]{}, vctNow_ = 0;
  uint32_t rng_ = 0x2651971;
  Reverb verb_;
  double env_ = 0;
  // scripted runs
  int mode_ = 0;
  double t_ = 0, dynoI_ = 0, dynoTarget_ = 0;
  int phase_ = 0, gear_ = 0;
  double v_ = 0, dist_ = 0, clutch_ = 0, scriptPedal_ = -1;
  std::array<double, kDynoBins> dynoSum_{};
  std::array<int, kDynoBins> dynoN_{};
};

}  // namespace sim
