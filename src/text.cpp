// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
#include "text.hpp"
#include <CoreGraphics/CoreGraphics.h>
#include <CoreText/CoreText.h>

namespace {
struct Spec { const char* name; float size; };
const Spec kSpec[kFaces] = {{"HelveticaNeue-Medium", 13}, {"HelveticaNeue-CondensedBlack", 17}, {"HelveticaNeue-CondensedBold", 34}, {"HelveticaNeue-CondensedBlack", 26}, {"HelveticaNeue", 11.5f}, {"HelveticaNeue-CondensedBlack", 76}};
const std::u16string kChars = [] { std::u16string s; for (char16_t c = 32; c < 127; c++) s += c; return s + u"\u00a9\u00b7\u2013\u00b0\u2019\u00d7\u215f\u2044"; }();
const std::u16string kMarkChars = u" ACDEFHILMNOST";   // HOLDFAST MAINTENANCE: big letters, so only the ones it needs

CTFontRef font(const char* n, float size) {
  CFStringRef s = CFStringCreateWithCString(nullptr, n, kCFStringEncodingUTF8);
  CTFontRef f = CTFontCreateWithName(s, size, nullptr);
  CFRelease(s);
  return f;
}
std::vector<uint32_t> decode(const std::string& s) {
  std::vector<uint32_t> o;
  for (size_t i = 0; i < s.size();) {
    unsigned char c = s[i];
    int n = c < 0x80 ? 1 : c < 0xe0 ? 2 : c < 0xf0 ? 3 : 4;
    uint32_t v = n == 1 ? c : c & (0xff >> (n + 1));
    for (int k = 1; k < n && i + k < s.size(); k++) v = v << 6 | (s[i + k] & 0x3f);
    o.push_back(v); i += n;
  }
  return o;
}
}  // namespace

void Canvas::build(float sc) {
  scale = sc;
  pixels.assign(kW * kH, 0);
  CGColorSpaceRef cs = CGColorSpaceCreateDeviceGray();
  CGContextRef c = CGBitmapContextCreate(pixels.data(), kW, kH, 8, kW, cs, (CGBitmapInfo)kCGImageAlphaNone);
  CGContextSetGrayFillColor(c, 1, 1);
  CGContextSetAllowsFontSmoothing(c, false);
  float x = 2, y = 2, row = 0;
  for (int f = 0; f < kFaces; f++) {
    g_[f].clear();
    CTFontRef ft = font(kSpec[f].name, kSpec[f].size * sc);
    for (char16_t ch : f == Mark ? kMarkChars : kChars) {
      CGGlyph gl; UniChar u = ch;
      if (!CTFontGetGlyphsForCharacters(ft, &u, &gl, 1)) continue;
      CGRect b; CGSize adv;
      CTFontGetBoundingRectsForGlyphs(ft, kCTFontOrientationHorizontal, &gl, &b, 1);
      CTFontGetAdvancesForGlyphs(ft, kCTFontOrientationHorizontal, &gl, &adv, 1);
      float ox = std::floor(b.origin.x) - 1, oy = std::floor(b.origin.y) - 1;
      float w = std::ceil(b.size.width) + 4, h = std::ceil(b.size.height) + 4;
      if (x + w + 2 > kW) { x = 2; y += row + 2; row = 0; }
      row = std::max(row, h);
      CGPoint p{x - ox, kH - (y + h) - oy};
      CTFontDrawGlyphs(ft, &gl, &p, 1, c);
      g_[f][ch] = {x / kW, y / kH, (x + w) / kW, (y + h) / kH, w, h, ox, -(oy + h), (float)adv.width};
      x += w + 2;
    }
    CFRelease(ft);
  }
  CGContextRelease(c); CGColorSpaceRelease(cs);
}

void Canvas::rect(float x, float y, float w, float h, float r, Color c, float o) {
  float s = scale;
  items.push_back({{x * s, y * s, w * s, h * s}, {}, {c.r, c.g, c.b, c.a}, {0, r * s, o * s, 0}});
}
void Canvas::line(float x0, float y0, float x1, float y1, float hw, Color c) {
  float s = scale;
  items.push_back({{x0 * s, y0 * s, x1 * s, y1 * s}, {}, {c.r, c.g, c.b, c.a}, {3, hw * s, 0, 0}});
}
float Canvas::width(Face f, const std::string& s) const {
  float w = 0;
  for (uint32_t u : decode(s)) { auto i = g_[f].find(u); if (i != g_[f].end()) w += i->second.adv; }
  return w / scale;
}
float Canvas::text(Face f, float x, float y, const std::string& s, Color c, float align) {
  float w = width(f, s), px = std::round((x - w * align) * scale), py = std::round(y * scale);
  for (uint32_t u : decode(s)) {
    auto i = g_[f].find(u);
    if (i == g_[f].end()) continue;
    const Glyph& g = i->second;
    items.push_back({{std::round(px + g.ox), py + g.oy, g.w, g.h}, {g.u0, g.v0, g.u1, g.v1}, {c.r, c.g, c.b, c.a}, {1, 0, 0, 0}});
    px += g.adv;
  }
  return w;
}

// The wall stripe borrows from the Pacer decal: heavy slab HEMI, then the
// capacity knocked out of a black band.
std::vector<uint8_t> wallDecal(int w, int h) {
  std::vector<uint8_t> px(w * h, 0);
  CGColorSpaceRef cs = CGColorSpaceCreateDeviceGray();
  CGContextRef c = CGBitmapContextCreate(px.data(), w, h, 8, w, cs, (CGBitmapInfo)kCGImageAlphaNone);
  float H = h, W = w;
  CTFontRef f = font("Rockwell-Bold", H * 0.86f);
  auto draw = [&](const char* s, float x, float base, float gray, float stretch) {
    CFStringRef str = CFStringCreateWithCString(nullptr, s, kCFStringEncodingUTF8);
    CGFloat g[2] = {gray, 1};
    CGColorRef col = CGColorCreate(cs, g);
    const void* k[] = {kCTFontAttributeName, kCTForegroundColorAttributeName}; const void* v[] = {f, col};
    CFDictionaryRef d = CFDictionaryCreate(nullptr, k, v, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFAttributedStringRef a = CFAttributedStringCreate(nullptr, str, d);
    CTLineRef l = CTLineCreateWithAttributedString(a);
    float tw = (float)CTLineGetTypographicBounds(l, nullptr, nullptr, nullptr) * stretch;
    CGContextSaveGState(c);
    CGContextTranslateCTM(c, x, base); CGContextScaleCTM(c, stretch, 1);
    CGContextSetTextPosition(c, 0, 0);
    CTLineDraw(l, c);
    CGContextRestoreGState(c);
    CFRelease(l); CFRelease(a); CFRelease(d); CGColorRelease(col); CFRelease(str);
    return tw;
  };
  float base = H * 0.22f, x = W * 0.235f, st = kBa ? 0.92f : 1.12f;
  float bandLo = H * 0.19f, bandHi = H * 0.86f;
  float end = x + draw(kMgb ? "MGB" : kClk ? "CLK" : kBa ? "FALCON" : "HEMI", x, base, 1, st) + H * 0.10f;
  CGContextSetGrayFillColor(c, 1, 1);
  CGContextFillRect(c, CGRectMake(end, bandLo, W - end, bandHi - bandLo));
  CGContextFillRect(c, CGRectMake(0, bandLo, x - H * 0.14f, bandHi - bandLo));
  CGContextFillRect(c, CGRectMake(0, H * 0.05f, W, H * 0.055f));       // thin pinstripe under it all
  draw(kMgb ? "1800" : kClk ? "240" : kBa ? "4.0" : k245 ? "245" : "265", end + H * 0.16f, base, 0, st);
  CFRelease(f); CGContextRelease(c); CGColorSpaceRelease(cs);
  return px;
}

std::vector<uint8_t> letterMask(const char* text, int h, int& w) {
  CGColorSpaceRef cs = CGColorSpaceCreateDeviceGray();
  CTFontRef f = font("Rockwell-Bold", h * 1.38f);
  CFStringRef str = CFStringCreateWithCString(nullptr, text, kCFStringEncodingUTF8);
  CGFloat g[2] = {1, 1};
  CGColorRef col = CGColorCreate(cs, g);
  const void* k[] = {kCTFontAttributeName, kCTForegroundColorAttributeName}; const void* v[] = {f, col};
  CFDictionaryRef d = CFDictionaryCreate(nullptr, k, v, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  CFAttributedStringRef a = CFAttributedStringCreate(nullptr, str, d);
  CTLineRef l = CTLineCreateWithAttributedString(a);
  w = (int)std::ceil(CTLineGetTypographicBounds(l, nullptr, nullptr, nullptr));
  std::vector<uint8_t> px(w * h, 0);
  CGContextRef c = CGBitmapContextCreate(px.data(), w, h, 8, w, cs, (CGBitmapInfo)kCGImageAlphaNone);
  CGContextSetTextPosition(c, 0, h * 0.03f);
  CTLineDraw(l, c);
  CGContextRelease(c); CFRelease(l); CFRelease(a); CFRelease(d); CGColorRelease(col); CFRelease(str); CFRelease(f); CGColorSpaceRelease(cs);
  return px;
}
