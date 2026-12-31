// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
#include <metal_stdlib>
using namespace metal;

struct Frame {
  float4x4 viewProj, view, shadowVP;
  float4 cam;        // xyz, floor y
  float4 key;        // direction to the main light
  float4 clip;       // plane: keep dot(p,xyz) < w
  float4 screen;     // w, h, 1/w, 1/h
  float4 misc;       // time, wall band low, band high, tan(half fov)
  float4 clip2;      // the V6's second saw cut
};
struct Draw {
  float4x4 model;
  float4 color;      // rgb, metal
  float4 mat;        // roughness, pattern, clipped, highlight
  float4 glow;       // rgb, strength
};

struct VIn { float3 p [[attribute(0)]]; float3 n [[attribute(1)]]; };
struct VOut {
  float4 pos [[position]];
  float3 world; float3 n; float3 obj; float3 on;
  float clip [[clip_distance]] [2];
};
// Pass 1 keeps what's behind the first plane. Pass 2 (V6 only) keeps what's in front of it but behind the second.
void saw(thread VOut& o, float3 w, float pass, constant Frame& f) {
  float a = f.clip.w - dot(w, f.clip.xyz);
  o.clip[0] = pass > 1.5 ? -a : pass > 0.5 ? a : 1.0;
  o.clip[1] = pass > 1.5 ? f.clip2.w - dot(w, f.clip2.xyz) : 1.0;
}
struct FIn { float4 pos [[position]]; float3 world; float3 n; float3 obj; float3 on; };

vertex VOut vsMain(VIn v [[stage_in]], constant Frame& f [[buffer(0)]], constant Draw& d [[buffer(1)]]) {
  VOut o;
  float4 w = d.model * float4(v.p, 1);
  o.pos = f.viewProj * w;
  o.world = w.xyz;
  o.n = (d.model * float4(v.n, 0)).xyz;
  o.obj = v.p; o.on = v.n;
  saw(o, w.xyz, d.mat.z, f);
  return o;
}
vertex VOut vsShadow(VIn v [[stage_in]], constant Frame& f [[buffer(0)]], constant Draw& d [[buffer(1)]]) {
  VOut o;
  float4 w = d.model * float4(v.p, 1);
  o.pos = f.shadowVP * w;
  o.world = w.xyz; o.n = v.n; o.obj = v.p; o.on = v.n;
  saw(o, w.xyz, d.mat.z, f);
  return o;
}
fragment float4 fsNone() { return float4(0); }

fragment float4 fsPre(FIn i [[stage_in]], constant Frame& f [[buffer(0)]], bool front [[front_facing]]) {
  float3 n = normalize(i.n) * (front ? 1.0 : -1.0);
  return float4((f.view * float4(n, 0)).xyz, -(f.view * float4(i.world, 1)).z);
}

// ---------------------------------------------------------------- noise
float hash(float3 p) { p = fract(p * 0.3183099 + 0.1); p *= 17.0; return fract(p.x * p.y * p.z * (p.x + p.y + p.z)); }
float vnoise(float3 x) {
  float3 p = floor(x), f = fract(x); f = f * f * (3 - 2 * f);
  return mix(mix(mix(hash(p), hash(p + float3(1,0,0)), f.x), mix(hash(p + float3(0,1,0)), hash(p + float3(1,1,0)), f.x), f.y),
             mix(mix(hash(p + float3(0,0,1)), hash(p + float3(1,0,1)), f.x), mix(hash(p + float3(0,1,1)), hash(p + float3(1,1,1)), f.x), f.y), f.z);
}
float3 bump(float3 n, float3 p, float scale, float amt) {
  float e = 0.35;
  float3 q = p * scale;
  float a = vnoise(q);
  float3 g = float3(vnoise(q + float3(e,0,0)) - a, vnoise(q + float3(0,e,0)) - a, vnoise(q + float3(0,0,e)) - a) / e;
  return normalize(n - amt * (g - n * dot(g, n)));
}

// -------------------------------------------------------- studio lighting
constant float3 kWall = float3(0.46, 0.40, 0.30);       // what the metal sees: mostly white cards, a hint of the room
float panel(float3 d, float3 c, float3 u, float3 v, float hu, float hv, float s) {
  float k = dot(d, c);
  if (k <= 0.02) return 0;
  float3 p = d / k;
  float a = abs(dot(p, u)), b = abs(dot(p, v));
  return smoothstep(hu + s, hu - s, a) * smoothstep(hv + s, hv - s, b);
}
float3 studio(float3 d, float r) {
  float s = 0.025 + r * 0.75;
  float3 floorC = kWall * 0.20, wallC = float3(0.50, 0.47, 0.42), roof = float3(0.075, 0.073, 0.07);
  float3 c = mix(floorC, wallC, smoothstep(-0.35 - r * 0.5, 0.05 + r * 0.5, d.y));
  c = mix(c, roof, smoothstep(0.38 - r * 0.45, 0.62 + r * 0.45, d.y));
  // the black stripe round the room, which is what makes chrome look like chrome
  c *= 1 - 0.74 * smoothstep(0.03 - r * 0.4, 0.07 + r * 0.2, d.y) * (1 - smoothstep(0.22 - r * 0.2, 0.27 + r * 0.4, d.y)) * (1 - 0.8 * r);
  float soften = 1.0 / (1.0 + 1.6 * r);
  c += float3(1.0, 0.98, 0.95) * 3.3 * soften * panel(d, normalize(float3(0.10, 1, 0.12)), float3(1,0,0), normalize(float3(0,-0.12,1)), 0.95, 0.34, s);
  float3 a = normalize(float3(0.75, 0.42, 0.80)), au = normalize(cross(float3(0,1,0), a)), av = cross(a, au);
  c += float3(1.0, 0.97, 0.92) * 2.5 * soften * panel(d, a, au, av, 0.20, 0.52, s);
  float3 b = normalize(float3(0.55, 0.38, -0.85)), bu = normalize(cross(float3(0,1,0), b)), bv = cross(b, bu);
  c += float3(0.93, 0.97, 1.0) * 2.5 * soften * panel(d, b, bu, bv, 0.24, 0.50, s);
  float3 e = normalize(float3(-1, 0.30, 0.05)), eu = normalize(cross(float3(0,1,0), e)), ev = cross(e, eu);
  c += float3(0.95, 0.98, 1.0) * 1.9 * soften * panel(d, e, eu, ev, 0.55, 0.20, s);
  return c;
}
float3 irradiance(float3 n) {
  float3 up = float3(1.02, 1.00, 0.97) * 1.15, side = kWall * 0.30 + 0.26, down = float3(0.20, 0.13, 0.05);
  float3 c = n.y > 0 ? mix(side, up, n.y * n.y * 0.75 + n.y * 0.25) : mix(side, down, -n.y);
  c += 0.34 * max(0.0, dot(n, normalize(float3(0.75, 0.42, 0.80)))) + 0.34 * max(0.0, dot(n, normalize(float3(0.55, 0.38, -0.85))));
  return c;
}

float shadow(float3 w, float3 n, constant Frame& f, depth2d<float> sm, sampler ss, float2 px) {
  float4 p = f.shadowVP * float4(w + n * 0.003, 1);
  float2 uv = p.xy * float2(0.5, -0.5) + 0.5;
  if (any(uv < 0.001) || any(uv > 0.999)) return 1;
  float rnd = fract(52.9829189 * fract(dot(px, float2(0.06711056, 0.00583715)))) * 6.2831853;
  float s = 0, z = p.z - 0.0009;
  for (int i = 0; i < 20; i++) {
    float r = sqrt((i + 0.5) / 20.0) * 0.0042, a = i * 2.39996 + rnd;
    s += sm.sample_compare(ss, uv + r * float2(cos(a), sin(a)), z);
  }
  return s / 20;
}

float3 shade(float3 base, float metal, float rough, float3 n, float3 v, float3 w, float ao, float sh, constant Frame& f) {
  float nv = max(dot(n, v), 0.02);
  float3 f0 = mix(float3(0.055), base, metal);
  float3 diff = base * (1 - metal);
  float3 r = reflect(-v, n);
  // environment
  float4 k = rough * float4(-1, -0.0275, -0.572, 0.022) + float4(1, 0.0425, 1.04, -0.04);
  float a = min(k.x * k.x, exp2(-9.28 * nv)) * k.x + k.y;
  float2 ab = float2(-1.04, 1.04) * a + k.zw;
  float specOcc = clamp(pow(nv + ao, exp2(-16 * rough - 1)) - 1 + ao, 0.0, 1.0);
  float3 c = diff * irradiance(n) * ao * 0.80;
  c += studio(r, rough) * (f0 * ab.x + ab.y) * specOcc * mix(0.55, 1.0, sh);
  // key light
  float3 l = f.key.xyz, h = normalize(l + v);
  float nl = max(dot(n, l), 0.0), nh = max(dot(n, h), 0.0), vh = max(dot(v, h), 0.0);
  float al = max(rough * rough, 0.02), d2 = nh * nh * (al * al - 1) + 1;
  float D = al * al / (M_PI_F * d2 * d2), kk = (rough + 1) * (rough + 1) / 8;
  float G = 1 / ((nl * (1 - kk) + kk) * (nv * (1 - kk) + kk) * 4);
  float3 F = f0 + (1 - f0) * pow(1 - vh, 5.0);
  c += (diff / M_PI_F * (1 - F) + min(D * G, 7.0) * F) * nl * sh * float3(1.0, 0.95, 0.88) * 3.1;
  return c;
}

fragment float4 fsMain(FIn i [[stage_in]], constant Frame& f [[buffer(0)]], constant Draw& d [[buffer(1)]], bool front [[front_facing]],
                       depth2d<float> sm [[texture(0)]], texture2d<float> aoT [[texture(1)]], texture2d<float> decal [[texture(2)]],
                       sampler ss [[sampler(0)]], sampler ls [[sampler(1)]], sampler ds [[sampler(2)]]) {
  float3 v = normalize(f.cam.xyz - i.world), n = normalize(i.n);
  if (!front) n = -n;
  int pat = int(d.mat.y + 0.5);
  float3 base = d.color.rgb;
  float metal = d.color.a, rough = d.mat.x;
  float ao = aoT.sample(ls, i.pos.xy * f.screen.zw).r;
  float3 mmP = i.obj * 1000;
  float fade = clamp(1.6 / max(length(f.cam.xyz - i.world), 0.2), 0.0, 1.0);

  if (pat == 1) {            // painted casting
    n = bump(n, mmP, 0.42, 0.030 * fade); n = bump(n, mmP, 0.06, 0.045);
    base *= 0.93 + 0.12 * vnoise(mmP * 0.03);
  } else if (pat == 2) {     // raw casting
    n = bump(n, mmP, 0.55, 0.026 * fade); n = bump(n, mmP, 0.05, 0.014);
    float g = vnoise(mmP * 0.05) * 0.7 + vnoise(mmP * 0.5) * 0.3 * fade;
    base *= 0.86 + 0.20 * g; rough += 0.10 * (g - 0.5);
  } else if (pat == 3) {     // polished, with faint lengthwise lines
    rough += 0.10 * vnoise(float3(mmP.x * 0.02, mmP.y * 2.2, mmP.z * 2.2));
  } else if (pat == 9) {     // machined
    base *= 0.92 + 0.12 * vnoise(float3(mmP.x * 0.6, mmP.y * 3.0, mmP.z * 0.6));
  } else if (pat == 4) {     // woven gauze round the filters
    float along = abs(i.on.y) > abs(i.on.x) ? mmP.x : mmP.y;
    float2 q = float2(along, mmP.z) / 3.4;
    q.x += 0.5 * fmod(floor(q.y), 2.0);
    float2 c = fract(q) - 0.5;
    float w = fwidth(q.x) + fwidth(q.y);
    float hole = 1 - smoothstep(0.30 - w * 0.5, 0.36 + w * 0.5, length(c));
    hole = mix(hole, 0.32, clamp(w * 1.3 - 0.35, 0.0, 1.0));
    base = mix(base, base * 0.05, hole); metal = mix(metal, 0.0, hole); rough = mix(rough, 0.9, hole);
    n = normalize(n + 0.35 * (1 - hole) * float3(c.x, 0, c.y) * clamp(1 - w, 0.0, 1.0));
  } else if (pat == 5) {
    rough = 0.62 + 0.2 * vnoise(mmP * 0.4);
  } else if (pat == 11) {
    n = normalize(n + 0.02 * float3(sin(mmP.x * 0.2 + f.misc.x * 9), 0, cos(mmP.z * 0.23 + f.misc.x * 8)));
  }

  float sh = shadow(i.world, n, f, sm, ss, i.pos.xy);
  if (pat == 7) {            // the room: flat paint, big soft falloff, the stripe
    float2 p = i.world.xz;
    float r = length(p), y = i.world.y;
    float lit = 0.62 + 0.38 * smoothstep(3.4, 0.6, r);
    float3 paint = base;
    float mark = 0;
    {
      float ang = 0.5 - atan2(-p.y, p.x) / (2 * M_PI_F);            // reads left to right from inside
      float2 uv = float2(fract(ang * 4 + 0.32), 1 - (y - f.misc.y) / (f.misc.z - f.misc.y));
      float2 gx = dfdx(float2(ang * 4, uv.y)), gy = dfdy(float2(ang * 4, uv.y));
      if (abs(gx.x) > 1) gx.x = 0;
      if (abs(gy.x) > 1) gy.x = 0;
      if (uv.y > 0.002 && uv.y < 0.998 && r > 2.6) mark = decal.sample(ds, uv, gradient2d(gx, gy)).r;
    }
    paint = mix(paint, d.glow.rgb, mark);
    float wallLight = mix(0.98, 0.62, smoothstep(0.2, 2.6, y));
    float3 c = paint * lit * wallLight * (0.42 + 0.58 * mix(1.0, sh, 0.85)) * mix(0.35, 1.0, ao) * 1.12;
    float blob = exp(-dot(p * float2(1.25, 2.6), p * float2(1.25, 2.6)) * 1.3) * smoothstep(0.1, 0.0, y - f.cam.w);
    c *= 1 - 0.42 * blob;
    float fr = pow(1 - max(dot(n, v), 0.0), 5.0);
    c += 0.10 * fr * paint;
    return float4(c, 1);
  }
  float3 c = shade(base, metal, clamp(rough, 0.04, 1.0), n, v, i.world, ao, sh, f);
  c += d.glow.rgb * d.glow.w;
  if (d.mat.w > 0) c = mix(c, c * 1.25 + float3(0.10, 0.085, 0.03), d.mat.w * (0.55 + 0.45 * pow(1 - max(dot(n, v), 0.0), 2.0)));
  return float4(c, 1);
}

// Extractor pipes: the first stretch from each port glows when it's worked hard.
fragment float4 fsHot(FIn i [[stage_in]], constant Frame& f [[buffer(0)]], constant Draw& d [[buffer(1)]], bool front [[front_facing]],
                      depth2d<float> sm [[texture(0)]], texture2d<float> aoT [[texture(1)]], sampler ss [[sampler(0)]], sampler ls [[sampler(1)]]) {
  float3 v = normalize(f.cam.xyz - i.world), n = normalize(i.n) * (front ? 1.0 : -1.0);
  float3 mmP = i.obj * 1000;
  float ao = aoT.sample(ls, i.pos.xy * f.screen.zw).r;
  float g = vnoise(mmP * 0.06);
  float blue = smoothstep(60.0, 260.0, mmP.y);
  float3 base = mix(d.color.rgb, mix(float3(0.42, 0.30, 0.18), float3(0.22, 0.22, 0.36), g), 0.55 * blue);
  float sh = shadow(i.world, n, f, sm, ss, i.pos.xy);
  float3 c = shade(base, 1, 0.34 + 0.12 * g, bump(n, mmP, 0.8, 0.04), v, i.world, ao, sh, f);
  float heat = d.glow.w * smoothstep(20.0, 310.0, mmP.y) * (0.80 + 0.35 * g);
  c += float3(0.95, 0.075, 0.008) * pow(heat, 2.6);
  return float4(c, 1);
}

// ------------------------------------------------------- sawn faces
struct CapU { float4 o, u, v, n; };      // a corner, two sides, and which way it faces
vertex VOut vsCap(uint id [[vertex_id]], constant Frame& f [[buffer(0)]], constant CapU& c [[buffer(1)]]) {
  float2 q[6] = {{0,0},{1,0},{1,1},{0,0},{1,1},{0,1}};
  VOut o;
  float3 w = c.o.xyz + c.u.xyz * q[id].x + c.v.xyz * q[id].y;
  o.world = w; o.n = c.n.xyz; o.obj = w; o.on = o.n; o.clip[0] = o.clip[1] = 1;
  o.pos = f.viewProj * float4(w, 1);
  return o;
}
fragment float4 fsCap(FIn i [[stage_in]], constant Frame& f [[buffer(0)]], constant Draw& d [[buffer(1)]], depth2d<float> sm [[texture(0)]], sampler ss [[sampler(0)]]) {
  float3 v = normalize(f.cam.xyz - i.world), n = normalize(i.n);
  float3 mmP = i.world * 1000;
  float lines = 0.5 + 0.5 * sin((mmP.x + mmP.y) * 1.3);
  float w = fwidth(mmP.x + mmP.y) * 1.3;
  lines = mix(lines, 0.5, clamp(w * 0.7, 0.0, 1.0));
  float3 base = d.color.rgb * (0.90 + 0.10 * lines) * (0.94 + 0.10 * vnoise(mmP * 0.25));
  n = normalize(n + float3(0.03, 0.03, 0) * (lines - 0.5));
  float sh = shadow(i.world, n, f, sm, ss, i.pos.xy);
  return float4(shade(base, 0.35, 0.42, n, v, i.world, 1, mix(0.6, 1.0, sh), f), 1);
}

// ----------------------------------------------- gas in the cylinders
fragment float4 fsGas(FIn i [[stage_in]], constant Frame& f [[buffer(0)]], constant Draw& d [[buffer(1)]]) {
  float3 v = normalize(f.cam.xyz - i.world), n = normalize(i.n);
  float edge = 1 - abs(dot(n, v));
  float3 p = i.world * 1000;
  float t = f.misc.x;
  float cloud = vnoise(p * 0.05 + float3(0, t * 3, t * 2)) * 0.6 + vnoise(p * 0.13 + float3(t * 5, 0, 0)) * 0.4;
  if (int(d.mat.y + 0.5) == 10) return float4(d.glow.rgb * d.glow.w, 0);
  float a = d.color.a * (0.55 + 0.55 * cloud) * (0.7 + 0.5 * edge);
  float3 glow = d.glow.rgb * d.glow.w * (0.45 + 1.1 * cloud);
  return float4(d.color.rgb * a + glow, a);
}

// ------------------------------------------------------- full-screen passes
struct FS { float4 pos [[position]]; float2 uv; };
vertex FS vsFull(uint id [[vertex_id]]) {
  FS o; float2 p = float2((id << 1) & 2, id & 2);
  o.pos = float4(p * 2 - 1, 0, 1); o.uv = float2(p.x, 1 - p.y); return o;
}
fragment float4 fsAO(FS i [[stage_in]], constant Frame& f [[buffer(0)]], texture2d<float> g [[texture(0)]], sampler s [[sampler(0)]]) {
  float4 c = g.sample(s, i.uv);
  if (c.w <= 0 || c.w > 15) return float4(1);
  float asp = f.screen.x * f.screen.w, th = f.misc.w;
  float2 ndc = float2(i.uv.x * 2 - 1, 1 - i.uv.y * 2);
  float3 p = float3(ndc * float2(asp, 1) * th * c.w, -c.w), n = normalize(c.xyz);
  float rnd = fract(52.9829189 * fract(dot(i.pos.xy, float2(0.06711056, 0.00583715)))) * 6.2831853;
  float occ = 0;
  const int N = 22;
  for (int k = 0; k < N; k++) {
    float t = (k + 0.5) / N, a = k * 2.39996 + rnd;
    float R = 0.012 + 0.13 * t * t;
    float2 off = float2(cos(a), sin(a)) * R / (c.w * th) * 0.5;
    float2 uv = i.uv + float2(off.x / asp, off.y);
    float4 q = g.sample(s, uv);
    if (q.w <= 0) continue;
    float2 nq = float2(uv.x * 2 - 1, 1 - uv.y * 2);
    float3 d = float3(nq * float2(asp, 1) * th * q.w, -q.w) - p;
    float l = length(d);
    occ += max(0.0, dot(n, d / max(l, 1e-5)) - 0.12) * smoothstep(R * 2.6 + 0.02, R * 0.6, l);
  }
  float ao = clamp(1 - occ / N * 2.5, 0.0, 1.0);
  return float4(ao * ao * 0.35 + ao * 0.65);
}
fragment float4 fsBlur(FS i [[stage_in]], constant Frame& f [[buffer(0)]], texture2d<float> a [[texture(0)]], texture2d<float> g [[texture(1)]], sampler s [[sampler(0)]], sampler s2 [[sampler(1)]]) {
  float z = g.sample(s2, i.uv).w, sum = 0, w = 0;
  for (int y = -2; y <= 2; y++) for (int x = -2; x <= 2; x++) {
    float2 uv = i.uv + float2(x, y) * f.screen.zw * 1.25;
    float k = exp(-abs(g.sample(s2, uv).w - z) * 90) + 1e-4;
    sum += a.sample(s, uv).r * k; w += k;
  }
  return float4(sum / w);
}
fragment float4 fsDown(FS i [[stage_in]], constant float4& u [[buffer(0)]], texture2d<float> t [[texture(0)]], sampler s [[sampler(0)]]) {
  float3 c = 0;
  for (int k = 0; k < 4; k++) c += min(t.sample(s, i.uv + (float2(k & 1, k >> 1) * 2 - 1) * u.xy).rgb, 30.0);
  c *= 0.25;
  if (u.z > 0) { float l = max(c.r, max(c.g, c.b)); c *= smoothstep(1.9, 5.0, l); }
  return float4(c, 1);
}
fragment float4 fsUp(FS i [[stage_in]], constant float4& u [[buffer(0)]], texture2d<float> t [[texture(0)]], sampler s [[sampler(0)]]) {
  float3 c = 0;
  for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) c += t.sample(s, i.uv + float2(x, y) * u.xy).rgb * (2 - abs(x)) * (2 - abs(y));
  return float4(c / 16 * u.z, 1);
}
float3 filmic(float3 x) {
  x *= 0.92;
  return clamp((x * (2.35 * x + 0.05)) / (x * (2.25 * x + 0.62) + 0.13), 0.0, 1.0);
}
fragment float4 fsFinal(FS i [[stage_in]], constant Frame& f [[buffer(0)]], texture2d<float> h [[texture(0)]], texture2d<float> b [[texture(1)]], sampler s [[sampler(0)]], sampler s2 [[sampler(1)]]) {
  float3 c = h.sample(s, i.uv).rgb + b.sample(s2, i.uv).rgb * 0.55;
  float2 q = i.uv - 0.5;
  c *= 1 - dot(q, q) * 0.42;
  c = filmic(c);
  c = mix(12.92 * c, 1.055 * pow(max(c, 0.0), 1 / 2.4) - 0.055, step(0.0031308, c));
  float n = fract(52.9829189 * fract(dot(i.pos.xy, float2(0.06711056, 0.00583715))));
  return float4(c + (n - 0.5) / 255, 1);
}

// ----------------------------------------------------------------- panel
struct UIItem { float4 rect; float4 uv; float4 color; float4 par; };   // par: kind, radius, thickness/a0, softness/a1
struct UIOut { float4 pos [[position]]; float2 p; float2 uv; float4 color [[flat]]; float4 par [[flat]]; float4 rect [[flat]]; };
vertex UIOut vsUI(uint id [[vertex_id]], uint inst [[instance_id]], constant float4& scr [[buffer(0)]], device const UIItem* it [[buffer(1)]]) {
  float2 q[6] = {{0,0},{1,0},{1,1},{0,0},{1,1},{0,1}};
  UIItem e = it[inst];
  UIOut o;
  int kind = int(e.par.x + 0.5);
  float2 p;
  if (kind == 3) {                                  // a line from rect.xy to rect.zw
    float2 a = e.rect.xy, b = e.rect.zw, d = normalize(b - a + 1e-5), n = float2(-d.y, d.x);
    float w = e.par.y + 1.5;
    p = mix(a - d * w, b + d * w, q[id].x) + n * w * (q[id].y * 2 - 1);
  } else {
    float g = kind == 1 ? 0 : 1.5;
    p = mix(e.rect.xy - g, e.rect.xy + e.rect.zw + g, q[id]);
  }
  o.p = p; o.uv = mix(e.uv.xy, e.uv.zw, q[id]); o.color = e.color; o.par = e.par; o.rect = e.rect;
  o.pos = float4(p.x * scr.x * 2 - 1, 1 - p.y * scr.y * 2, 0, 1);
  return o;
}
fragment float4 fsUI(UIOut i [[stage_in]], texture2d<float> atlas [[texture(0)]], sampler s [[sampler(0)]]) {
  int kind = int(i.par.x + 0.5);
  float a = 1;
  if (kind == 1) a = atlas.sample(s, i.uv).r;
  else if (kind == 3) {
    float2 pa = i.p - i.rect.xy, ba = i.rect.zw - i.rect.xy;
    float h = clamp(dot(pa, ba) / max(dot(ba, ba), 1e-4), 0.0, 1.0);
    a = clamp(i.par.y + 0.5 - length(pa - ba * h), 0.0, 1.0);
  } else {
    float2 c = i.rect.xy + i.rect.zw / 2, h = i.rect.zw / 2, q = abs(i.p - c) - h + i.par.y;
    float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - i.par.y;
    a = clamp(0.5 - d, 0.0, 1.0);
    if (i.par.z > 0) a *= clamp(d + i.par.z + 0.5, 0.0, 1.0);       // outline only
  }
  a *= i.color.a;
  return float4(i.color.rgb * a, a);
}
