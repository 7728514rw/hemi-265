// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Draws the program's icon: the cutaway's firing cylinder on the Pacer yellow.
#include <cstdlib>
#include "../src/text.hpp"
int main(int c, char** a) {
  if (c < 2 || !SDL_Init(SDL_INIT_VIDEO)) return 1;
  Model m = buildModel();
  Renderer r;
  if (!r.init(nullptr, "src/shaders.metal", m)) { SDL_Log("%s", r.error.c_str()); return 1; }
  std::vector<uint8_t> none(64 * 64, 0);
  r.setDecal(none, 64, 64); r.setAtlas(none, 64, 64);
  View v; v.at = per(Vec3{0.0f, 0.075f, -0.06f}, Vec3{0.0f, 0.075f, -0.06f}, Vec3{0.02f, 0.10f, -0.05f}, Vec3{0.03f, 0.10f, 0}, Vec3{0.02f, 0.12f, -0.02f}); v.fov = rad(26);
  float y = rad(140), p = rad(15), d = per(2.35f, 2.35f, 1.95f, 2.15f, 2.45f);
  v.eye = v.at + Vec3{std::sin(y) * std::cos(p), std::sin(p), std::cos(y) * std::cos(p)} * d;
  v.openPipes = true; v.theta = 20;
  return !r.shot(v, {}, 1024, 1024, a[1]);
}
