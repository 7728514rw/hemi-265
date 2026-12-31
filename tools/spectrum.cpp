// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Prints how loud each engine order and each octave band is in a slice of a WAV.
// usage: spectrum file.wav start seconds rpm
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>
int main(int c, char** v) {
  if (c < 5) return 1;
  FILE* f = fopen(v[1], "rb"); fseek(f, 44, SEEK_SET);
  double st = atof(v[2]), len = atof(v[3]), rpm = atof(v[4]);
  fseek(f, 44 + (long)(st * 48000) * 4, SEEK_SET);
  int n = (int)(len * 48000); std::vector<int16_t> b(n * 2); n = (int)fread(b.data(), 4, n, f);
  std::vector<double> x(n); double e = 0, pk = 0;
  for (int i = 0; i < n; i++) { x[i] = (b[2 * i] + b[2 * i + 1]) / 65536.0; e += x[i] * x[i]; pk = fmax(pk, fabs(x[i])); }
  auto mag = [&](double hz) { double r = 0, q = 0, p = 0, d = 2 * M_PI * hz / 48000; for (int i = 0; i < n; i++) { double w = 0.5 - 0.5 * cos(2 * M_PI * i / n); r += x[i] * w * cos(p); q += x[i] * w * sin(p); p += d; } return 4 * sqrt(r * r + q * q) / n; };
  printf("rms %.1f dB  crest %.1f dB\norders:", 10 * log10(e / n), 20 * log10(pk / sqrt(e / n)));
  for (double o : {0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.5, 6.0, 7.5, 9.0, 12.0, 15.0, 18.0}) { double m = 0; for (int k = -6; k <= 6; k++) m = fmax(m, mag(o * rpm / 60 * (1 + k * 0.004))); printf(" %.1f:%.0f", o, 20 * log10(m + 1e-9)); }
  printf("\nbands:");
  for (double lo = 31; lo < 12000; lo *= 2) { double s = 0; int m = 60; for (int k = 0; k < m; k++) { double a = mag(lo * pow(2, (k + .5) / m)); s += a * a; } printf(" %.0f:%.0f", lo, 10 * log10(s / m * lo + 1e-12)); }
  printf("\n");
}
