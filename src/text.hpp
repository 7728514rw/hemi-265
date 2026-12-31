// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Lettering, drawn once with macOS's own text system into one texture.
#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <vector>
#include "render.hpp"

struct Color { float r, g, b, a = 1; };
enum Face { Label = 0, Heavy, Digits, Big, Small, Mark, kFaces };   // Mark is only for the watermark

class Canvas {                          // builds one frame of 2D, in points
 public:
  void build(float scale);              // (re)draws the glyphs for this screen density
  void clear() { items.clear(); }
  void rect(float x, float y, float w, float h, float r, Color c, float outline = 0);
  void line(float x0, float y0, float x1, float y1, float half, Color c);
  float text(Face f, float x, float y, const std::string& s, Color c, float align = 0);   // y = baseline
  float width(Face f, const std::string& s) const;
  std::vector<UIItem> items;
  std::vector<uint8_t> pixels;
  static constexpr int kW = 2048, kH = 1024;
  float scale = 2;

 private:
  struct Glyph { float u0, v0, u1, v1, w, h, ox, oy, adv; };
  std::map<uint32_t, Glyph> g_[kFaces];
};

std::vector<uint8_t> wallDecal(int w, int h);
// Slab lettering as a black and white bitmap, tightly cropped; w comes back filled in.
std::vector<uint8_t> letterMask(const char* text, int h, int& w);
