// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Renders the engine to WAV files without opening a window, and prints what it did.
#include "../src/engine_sim.hpp"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
using namespace sim;
static void wav(const std::string& p, const std::vector<float>& s) {
  FILE* f = fopen(p.c_str(), "wb");
  uint32_t n = (uint32_t)s.size() * 2, r = 48000, br = r * 4, x; uint16_t h;
  fwrite("RIFF", 1, 4, f); x = 36 + n; fwrite(&x, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f);
  x = 16; fwrite(&x, 4, 1, f); h = 1; fwrite(&h, 2, 1, f); h = 2; fwrite(&h, 2, 1, f);
  fwrite(&r, 4, 1, f); fwrite(&br, 4, 1, f); h = 4; fwrite(&h, 2, 1, f); h = 16; fwrite(&h, 2, 1, f);
  fwrite("data", 1, 4, f); fwrite(&n, 4, 1, f);
  for (float v : s) { int16_t i = (int16_t)(std::fmax(-1, std::fmin(1, v)) * 32000); fwrite(&i, 2, 1, f); }
  fclose(f);
}
int main(int argc, char** argv) {
  std::string dir = argc > 1 ? argv[1] : ".", what = argc > 2 ? argv[2] : "all";
  bool open = argc > 3 && !strcmp(argv[3], "open");
  Engine e; e.ctl.volume = 0.9f; e.ctl.openPipes = open;
  if (const char* solo = getenv("SOLO")) { e.ctl.flat = true; e.ctl.gainIntake = *solo == 'i'; e.ctl.gainExhaust = *solo == 'e'; e.ctl.gainMech = *solo == 'm'; }
  std::vector<float> all;
  double t = 0, lastPrint = -1;
  auto t0 = std::chrono::steady_clock::now();
  auto run = [&](double sec, bool print = true) {
    float buf[512];
    for (double end = t + sec; t < end; t += 256.0 / 48000) {
      e.render(buf, 256); all.insert(all.end(), buf, buf + 512);
      if (print && t - lastPrint > 0.25) {
        lastPrint = t; double pk = 0; for (float v : buf) pk = std::fmax(pk, std::fabs(v));
        printf("%6.2fs rpm %5.0f  Nm %6.1f  pedal %.2f  exK %4.0f  pk %3.0fbar  lvl %.2f  g%d %3.0fkm/h\n", t, (float)e.tel.rpm, (float)e.tel.torque,
               (float)e.tel.throttle, (float)e.tel.exhaustK, (float)e.tel.peakBar, pk, (int)e.tel.gear, (float)e.tel.speedKmh);
      }
    }
  };
  e.ctl.ignition = true; run(0.3); e.ctl.starter = true;
  double st = t; while (e.tel.rpm < 600 && t - st < 6) run(0.02); 
  printf("caught after %.2fs\n", t - st); e.ctl.starter = false;
  run(5);
  if (what == "all" || what == "blip") {
    for (float p : {0.35f, 0.6f, 1.0f}) { e.ctl.pedal = p; run(0.45); e.ctl.pedal = 0; run(2.6); }
    e.ctl.pedal = 0.12f; run(3); e.ctl.pedal = 0; run(2);
  }
  if (what == "mix") { e.ctl.mode = 1; run(2.4 + (4400 - kDynoFrom) / 330.0 + 1); e.ctl.mode = 0; run(1.0); e.ctl.pedal = 0.12f; run(1.5); }
  if (what == "all" || what == "dyno") {
    e.ctl.mode = 1; run(0.2); while (e.ctl.mode == 1) run(0.1, false);
    run(2.5);
    double bt = 0, bh = 0; int rt = 0, rh = 0;
    for (int i = 11; i < kDynoBins; i++) { double nm = e.tel.dynoNm[i]; if (nm <= 0) continue; double hp = nm * i * 100 * kPi / 30 / 745.7;
      if (i % 3 == 0) printf("  %4d rpm  %5.1f Nm %5.1f lbft %5.1f hp\n", i * 100, nm, nm * 0.73756, hp);
      if (nm > bt) bt = nm, rt = i * 100; if (hp > bh) bh = hp, rh = i * 100; }
    printf(kBa ? "PEAK %.0f lbft @ %d, %.0f hp @ %d  (factory E-Gas: 274 @ 3000, 209 @ 4750)\n" : kMgb ? "PEAK %.0f lbft @ %d, %.0f hp @ %d  (factory 1.8: 105 @ 2500, 94-95 @ 5500)\n" : kClk ? "PEAK %.0f lbft @ %d, %.0f hp @ %d  (factory CLK 240: 177 @ 4500, 168 @ 5500)\n" : k245 ? "PEAK %.0f lbft @ %d, %.0f hp @ %d  (factory two-barrel 245: 240 @ 2000, 185 @ 4600)\n" : "PEAK %.0f lbft @ %d, %.0f hp @ %d  (factory E49: 320 @ 4100-4400, 302 @ 5600)\n", bt * 0.73756, rt, bh, rh);
  }
  if (what == "all" || what == "gears") {
    e.ctl.mode = 2; run(0.2); while (e.ctl.mode == 2 && t < 90) run(0.1); run(2);
    printf("0-100 %.1fs, quarter %.1fs @ %.0f km/h%s\n", (float)e.tel.zeroTo100, (float)e.tel.quarter, (float)e.tel.quarterKmh, !k265 ? "" : " (E49 road tests: quarter about 14.4)");
  }
  if (what == "all") { e.ctl.ignition = false; run(3); }
  double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  printf("rendered %.1fs in %.2fs (%.0f%% of one core)\n", t, el, 100 * el / t);
  wav(dir + "/" + what + (open ? "-open" : "") + ".wav", all);
}
