// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Takes pictures of the model without opening a window.
// usage: look out.png yaw pitch dist [cut mm] [theta] [moving 0/1] [tx ty tz] [w h] [fov] [exhaustK] [open] [roll]
#include <cstdlib>
#include "../src/text.hpp"
int main(int c, char** a) {
  auto A = [&](int i, double d) { return c > i ? atof(a[i]) : d; };
  if (!SDL_Init(SDL_INIT_VIDEO)) { SDL_Log("%s", SDL_GetError()); return 1; }
  Model m = buildModel();
  Renderer r;
  if (!r.init(nullptr, "src/shaders.metal", m)) { SDL_Log("init: %s", r.error.c_str()); return 1; }
  r.setDecal(wallDecal(4096, 512), 4096, 512);
  Canvas cv; cv.build(2); r.setAtlas(cv.pixels, Canvas::kW, Canvas::kH);
  View v;
  float yaw = rad((float)A(2, 40)), pit = rad((float)A(3, 12)), d = (float)A(4, 1.7);
  v.at = {(float)A(8, 0) / 1000, (float)A(9, 90) / 1000, (float)A(10, 0) / 1000};
  v.eye = v.at + Vec3{std::sin(yaw) * std::cos(pit), std::sin(pit), std::cos(yaw) * std::cos(pit)} * d;
  v.cut = (float)A(5, 1000) / 1000; v.theta = A(6, 20); v.movingOnly = A(7, 0) > 0.5; v.firing = true;
  v.fov = rad((float)A(13, 33)); v.exhaustK = (float)A(14, 300); v.openPipes = A(15, 0) > 0.5;
  v.roll = rad((float)A(16, 0)); v.shake = RX(v.roll);
  bool ok = r.shot(v, {}, (int)A(11, 1600), (int)A(12, 1000), a[1]);
  if (!ok) SDL_Log("save: %s", SDL_GetError());
  return !ok;
}
