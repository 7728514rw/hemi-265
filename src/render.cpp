// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
#include "render.hpp"
#include "engine_sim.hpp"
#include <cstring>
#include <fstream>
#include <sstream>

namespace {
constexpr int kShadow = 4096, kMaxUI = 6000;
constexpr auto kHDR = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
constexpr auto kDS = SDL_GPU_TEXTUREFORMAT_D32_FLOAT_S8_UINT;
struct FrameU { Mat4 viewProj, view, shadowVP; Vec4 cam, key, clip, screen, misc, clip2; };
struct DrawU { Mat4 model; Vec4 color, mat, glow; };
struct CapU { Vec4 o, u, v, n; };        // a corner, two sides, and which way it faces
}  // namespace

SDL_GPUShader* Renderer::shader(const char* fn, bool frag, int samplers, int uniforms, int storage) {
  SDL_GPUShaderCreateInfo c{};
  c.code = (const Uint8*)src_.c_str(); c.code_size = src_.size() + 1;
  c.entrypoint = fn; c.format = SDL_GPU_SHADERFORMAT_MSL;
  c.stage = frag ? SDL_GPU_SHADERSTAGE_FRAGMENT : SDL_GPU_SHADERSTAGE_VERTEX;
  c.num_samplers = samplers; c.num_uniform_buffers = uniforms; c.num_storage_buffers = storage;
  SDL_GPUShader* s = SDL_CreateGPUShader(dev_, &c);
  if (!s && error.empty()) error = std::string(fn) + ": " + SDL_GetError();
  return s;
}
SDL_GPUTexture* Renderer::tex(SDL_GPUTextureFormat f, int w, int h, SDL_GPUTextureUsageFlags u, SDL_GPUSampleCount sc, int mips) {
  SDL_GPUTextureCreateInfo c{};
  c.type = SDL_GPU_TEXTURETYPE_2D; c.format = f; c.usage = u;
  c.width = std::max(1, w); c.height = std::max(1, h); c.layer_count_or_depth = 1; c.num_levels = mips; c.sample_count = sc;
  return SDL_CreateGPUTexture(dev_, &c);
}

SDL_GPUTexture* Renderer::upload(const std::vector<uint8_t>& px, int w, int h, bool mips) {
  int lv = 1;
  if (mips) while ((std::max(w, h) >> lv) > 0) lv++;
  SDL_GPUTexture* t = tex(SDL_GPU_TEXTUREFORMAT_R8_UNORM, w, h, SDL_GPU_TEXTUREUSAGE_SAMPLER | (mips ? SDL_GPU_TEXTUREUSAGE_COLOR_TARGET : 0), SDL_GPU_SAMPLECOUNT_1, lv);
  SDL_GPUTransferBufferCreateInfo tc{SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD, (Uint32)px.size(), 0};
  SDL_GPUTransferBuffer* tb = SDL_CreateGPUTransferBuffer(dev_, &tc);
  memcpy(SDL_MapGPUTransferBuffer(dev_, tb, false), px.data(), px.size());
  SDL_UnmapGPUTransferBuffer(dev_, tb);
  auto* cmd = SDL_AcquireGPUCommandBuffer(dev_);
  auto* cp = SDL_BeginGPUCopyPass(cmd);
  SDL_GPUTextureTransferInfo src{tb, 0, (Uint32)w, (Uint32)h};
  SDL_GPUTextureRegion dst{}; dst.texture = t; dst.w = w; dst.h = h; dst.d = 1;
  SDL_UploadToGPUTexture(cp, &src, &dst, false);
  SDL_EndGPUCopyPass(cp);
  if (mips) SDL_GenerateMipmapsForGPUTexture(cmd, t);
  SDL_SubmitGPUCommandBuffer(cmd);
  SDL_ReleaseGPUTransferBuffer(dev_, tb);
  return t;
}
void Renderer::setAtlas(const std::vector<uint8_t>& px, int w, int h) { if (atlas_) SDL_ReleaseGPUTexture(dev_, atlas_); atlas_ = upload(px, w, h, false); }
void Renderer::setDecal(const std::vector<uint8_t>& px, int w, int h) { decal_ = upload(px, w, h, true); }

bool Renderer::init(SDL_Window* win, const std::string& path, Model& model) {
  m_ = &model; win_ = win;
  std::ifstream f(path); std::stringstream ss; ss << f.rdbuf(); src_ = ss.str();
  if (src_.empty()) { error = "can't read " + path; return false; }
  dev_ = SDL_CreateGPUDevice(SDL_GPU_SHADERFORMAT_MSL, false, nullptr);
  if (!dev_) { error = SDL_GetError(); return false; }
  if (win) {
    if (!SDL_ClaimWindowForGPUDevice(dev_, win)) { error = SDL_GetError(); return false; }
    outF_ = SDL_GetGPUSwapchainTextureFormat(dev_, win);
  }

  // geometry: everything in one pair of buffers
  std::vector<Vertex> V; std::vector<uint32_t> I;
  auto put = [&](const MeshData& d, uint32_t& first, uint32_t& count, uint32_t& base) {
    first = (uint32_t)I.size(); count = (uint32_t)d.i.size(); base = (uint32_t)V.size();
    V.insert(V.end(), d.v.begin(), d.v.end()); I.insert(I.end(), d.i.begin(), d.i.end());
  };
  for (Part& p : model.parts) {
    put(p.mesh, p.first, p.count, p.base);
    if (p.hasSolid) put(p.solid, p.sFirst, p.sCount, p.sBase);
    else { p.sFirst = p.first; p.sCount = p.count; p.sBase = p.base; }
  }
  SDL_Log("%zu parts, %zu triangles", model.parts.size(), I.size() / 3);
  Uint32 vs = (Uint32)(V.size() * sizeof(Vertex)), is = (Uint32)(I.size() * 4);
  SDL_GPUBufferCreateInfo bc{SDL_GPU_BUFFERUSAGE_VERTEX, vs, 0}; vb_ = SDL_CreateGPUBuffer(dev_, &bc);
  bc = {SDL_GPU_BUFFERUSAGE_INDEX, is, 0}; ib_ = SDL_CreateGPUBuffer(dev_, &bc);
  bc = {SDL_GPU_BUFFERUSAGE_GRAPHICS_STORAGE_READ, kMaxUI * sizeof(UIItem), 0}; uib_ = SDL_CreateGPUBuffer(dev_, &bc);
  SDL_GPUTransferBufferCreateInfo tc{SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD, vs + is, 0};
  auto* tb = SDL_CreateGPUTransferBuffer(dev_, &tc);
  auto* mp = (uint8_t*)SDL_MapGPUTransferBuffer(dev_, tb, false);
  memcpy(mp, V.data(), vs); memcpy(mp + vs, I.data(), is);
  SDL_UnmapGPUTransferBuffer(dev_, tb);
  tc.size = kMaxUI * sizeof(UIItem); uit_ = SDL_CreateGPUTransferBuffer(dev_, &tc);
  auto* cmd = SDL_AcquireGPUCommandBuffer(dev_);
  auto* cp = SDL_BeginGPUCopyPass(cmd);
  SDL_GPUTransferBufferLocation a{tb, 0}, b{tb, vs};
  SDL_GPUBufferRegion ra{vb_, 0, vs}, rb{ib_, 0, is};
  SDL_UploadToGPUBuffer(cp, &a, &ra, false); SDL_UploadToGPUBuffer(cp, &b, &rb, false);
  SDL_EndGPUCopyPass(cp); SDL_SubmitGPUCommandBuffer(cmd);
  SDL_ReleaseGPUTransferBuffer(dev_, tb);

  // samplers
  SDL_GPUSamplerCreateInfo sc{};
  sc.min_filter = sc.mag_filter = SDL_GPU_FILTER_LINEAR; sc.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_LINEAR;
  sc.address_mode_u = sc.address_mode_v = sc.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
  sLin_ = SDL_CreateGPUSampler(dev_, &sc);
  auto s2 = sc; s2.enable_compare = true; s2.compare_op = SDL_GPU_COMPAREOP_LESS_OR_EQUAL; sCmp_ = SDL_CreateGPUSampler(dev_, &s2);
  s2 = sc; s2.min_filter = s2.mag_filter = SDL_GPU_FILTER_NEAREST; sPt_ = SDL_CreateGPUSampler(dev_, &s2);
  s2 = sc; s2.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_REPEAT; s2.max_lod = 12; s2.enable_anisotropy = true; s2.max_anisotropy = 8; sMip_ = SDL_CreateGPUSampler(dev_, &s2);
  shadow_ = tex(SDL_GPU_TEXTUREFORMAT_D32_FLOAT, kShadow, kShadow, SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER);

  // pipelines
  SDL_GPUVertexBufferDescription vd{0, sizeof(Vertex), SDL_GPU_VERTEXINPUTRATE_VERTEX, 0};
  SDL_GPUVertexAttribute at[2] = {{0, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3, 0}, {1, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3, 12}};
  auto pipe = [&](SDL_GPUShader* v, SDL_GPUShader* fr, bool mesh, SDL_GPUTextureFormat color, SDL_GPUTextureFormat depth, bool ms, auto tweak) {
    SDL_GPUGraphicsPipelineCreateInfo c{};
    SDL_GPUColorTargetDescription ct{};
    ct.format = color;
    c.vertex_shader = v; c.fragment_shader = fr; c.primitive_type = SDL_GPU_PRIMITIVETYPE_TRIANGLELIST;
    if (mesh) { c.vertex_input_state = {&vd, 1, at, 2}; }
    c.rasterizer_state.front_face = SDL_GPU_FRONTFACE_COUNTER_CLOCKWISE;
    c.rasterizer_state.enable_depth_clip = true;
    c.multisample_state.sample_count = ms ? SDL_GPU_SAMPLECOUNT_4 : SDL_GPU_SAMPLECOUNT_1;
    if (depth != SDL_GPU_TEXTUREFORMAT_INVALID) {
      c.target_info.has_depth_stencil_target = true; c.target_info.depth_stencil_format = depth;
      c.depth_stencil_state.enable_depth_test = c.depth_stencil_state.enable_depth_write = true;
      c.depth_stencil_state.compare_op = SDL_GPU_COMPAREOP_LESS_OR_EQUAL;
    }
    if (color != SDL_GPU_TEXTUREFORMAT_INVALID) { c.target_info.num_color_targets = 1; c.target_info.color_target_descriptions = &ct; }
    tweak(c, ct);
    auto* p = SDL_CreateGPUGraphicsPipeline(dev_, &c);
    if (!p && error.empty()) error = std::string("pipeline: ") + SDL_GetError();
    return p;
  };
  auto none = [](auto&, auto&) {};
  constexpr auto NOF = SDL_GPU_TEXTUREFORMAT_INVALID;
  auto* vm = shader("vsMain", false, 0, 2); auto* vS = shader("vsShadow", false, 0, 2); auto* vf = shader("vsFull", false, 0, 0);
  auto* fn = shader("fsNone", true, 0, 0);
  pShadow_ = pipe(vS, fn, true, NOF, SDL_GPU_TEXTUREFORMAT_D32_FLOAT, false, [](auto& c, auto&) {
    c.rasterizer_state.enable_depth_bias = true; c.rasterizer_state.depth_bias_constant_factor = 2; c.rasterizer_state.depth_bias_slope_factor = 2; });
  pPre_ = pipe(vm, shader("fsPre", true, 0, 1), true, kHDR, SDL_GPU_TEXTUREFORMAT_D32_FLOAT, false, none);
  pMain_ = pipe(vm, shader("fsMain", true, 3, 2), true, kHDR, kDS, true, none);
  pHot_ = pipe(vm, shader("fsHot", true, 2, 2), true, kHDR, kDS, true, none);
  // How many solids is each pixel of the saw plane inside? Count back faces up, front faces down.
  pCount_ = pipe(vm, fn, true, kHDR, kDS, true, [](auto& c, auto& t) {
    t.blend_state.enable_color_write_mask = true; t.blend_state.color_write_mask = 0;
    auto& d = c.depth_stencil_state;
    d.enable_depth_test = false; d.enable_depth_write = false; d.enable_stencil_test = true; d.compare_mask = d.write_mask = 0xff;
    d.front_stencil_state = {SDL_GPU_STENCILOP_DECREMENT_AND_WRAP, SDL_GPU_STENCILOP_DECREMENT_AND_WRAP, SDL_GPU_STENCILOP_DECREMENT_AND_WRAP, SDL_GPU_COMPAREOP_ALWAYS};
    d.back_stencil_state = {SDL_GPU_STENCILOP_INCREMENT_AND_WRAP, SDL_GPU_STENCILOP_INCREMENT_AND_WRAP, SDL_GPU_STENCILOP_INCREMENT_AND_WRAP, SDL_GPU_COMPAREOP_ALWAYS};
  });
  pCap_ = pipe(shader("vsCap", false, 0, 2), shader("fsCap", true, 1, 2), false, kHDR, kDS, true, [](auto& c, auto&) {
    auto& d = c.depth_stencil_state;
    d.enable_stencil_test = true; d.compare_mask = d.write_mask = 0xff;
    d.front_stencil_state = {SDL_GPU_STENCILOP_REPLACE, SDL_GPU_STENCILOP_REPLACE, SDL_GPU_STENCILOP_REPLACE, SDL_GPU_COMPAREOP_LESS};
    d.back_stencil_state = d.front_stencil_state;
  });
  auto blend = [](auto& t, SDL_GPUBlendFactor dst) {
    t.blend_state.enable_blend = true;
    t.blend_state.src_color_blendfactor = t.blend_state.src_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    t.blend_state.dst_color_blendfactor = t.blend_state.dst_alpha_blendfactor = dst;
    t.blend_state.color_blend_op = t.blend_state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
  };
  pGas_ = pipe(vm, shader("fsGas", true, 0, 2), true, kHDR, kDS, true, [&](auto& c, auto& t) {
    c.depth_stencil_state.enable_depth_write = false; c.rasterizer_state.cull_mode = SDL_GPU_CULLMODE_BACK; blend(t, SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA); });
  pAO_ = pipe(vf, shader("fsAO", true, 1, 1), false, SDL_GPU_TEXTUREFORMAT_R8_UNORM, NOF, false, none);
  pBlur_ = pipe(vf, shader("fsBlur", true, 2, 1), false, SDL_GPU_TEXTUREFORMAT_R8_UNORM, NOF, false, none);
  pDown_ = pipe(vf, shader("fsDown", true, 1, 1), false, kHDR, NOF, false, none);
  pUp_ = pipe(vf, shader("fsUp", true, 1, 1), false, kHDR, NOF, false, [&](auto&, auto& t) { blend(t, SDL_GPU_BLENDFACTOR_ONE); });
  pFinal_ = pipe(vf, shader("fsFinal", true, 2, 1), false, outF_, NOF, false, none);
  pUI_ = pipe(shader("vsUI", false, 0, 1, 1), shader("fsUI", true, 1, 0), false, outF_, NOF, false, [&](auto&, auto& t) { blend(t, SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA); });
  return error.empty();
}

void Renderer::targets(int w, int h) {
  if (w == w_ && h == h_) return;
  w_ = w; h_ = h;
  for (auto** t : {&pre_, &preD_, &ao_, &ao2_, &msaa_, &msaaD_, &hdr_, &bloom_[0], &bloom_[1], &bloom_[2], &bloom_[3], &bloom_[4]})
    if (*t) { SDL_ReleaseGPUTexture(dev_, *t); *t = nullptr; }
  const auto CT = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET, SM = SDL_GPU_TEXTUREUSAGE_SAMPLER, DT = SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET;
  pre_ = tex(kHDR, w, h, CT | SM); preD_ = tex(SDL_GPU_TEXTUREFORMAT_D32_FLOAT, w, h, DT);
  ao_ = tex(SDL_GPU_TEXTUREFORMAT_R8_UNORM, w, h, CT | SM); ao2_ = tex(SDL_GPU_TEXTUREFORMAT_R8_UNORM, w, h, CT | SM);
  msaa_ = tex(kHDR, w, h, CT, SDL_GPU_SAMPLECOUNT_4); msaaD_ = tex(kDS, w, h, DT, SDL_GPU_SAMPLECOUNT_4);
  hdr_ = tex(kHDR, w, h, CT | SM);
  for (int i = 0; i < 5; i++) bloom_[i] = tex(kHDR, w >> (i + 1), h >> (i + 1), CT | SM);
}

void Renderer::draw(SDL_GPUCommandBuffer* cmd, SDL_GPUTexture* out, int w, int h, const View& v, const std::vector<UIItem>& ui) {
  targets(w, h);
  if (!ui.empty()) {
    auto* p = SDL_MapGPUTransferBuffer(dev_, uit_, true);
    size_t n = std::min(ui.size(), (size_t)kMaxUI);
    memcpy(p, ui.data(), n * sizeof(UIItem));
    SDL_UnmapGPUTransferBuffer(dev_, uit_);
    auto* cp = SDL_BeginGPUCopyPass(cmd);
    SDL_GPUTransferBufferLocation a{uit_, 0}; SDL_GPUBufferRegion r{uib_, 0, (Uint32)(n * sizeof(UIItem))};
    SDL_UploadToGPUBuffer(cp, &a, &r, true);
    SDL_EndGPUCopyPass(cp);
  }
  FrameU F;
  F.view = lookAt(v.eye, v.at, {0, 1, 0});
  F.viewProj = perspective(v.fov, (float)w / h, 0.06f, 14) * F.view;
  lastViewProj = F.viewProj;
  Vec3 key = norm({0.38f, 1.0f, 0.46f});
  F.shadowVP = ortho(3.0f, 3.0f, 0.1f, 6.0f) * lookAt(Vec3{-0.15f, 0, 0} + key * 3.0f, {-0.15f, 0, 0}, {1, 0, 0});
  F.cam = {v.eye.x, v.eye.y, v.eye.z, kFloorY * 0.001f};
  F.key = {key.x, key.y, key.z, 0};
  bool cutting = v.cut < 0.27f;
  F.clip = {0, 0, 1, v.cut};
  if (kClk) { Vec3 a = v.sawA(), b = v.sawB(); F.clip = {a.x, a.y, a.z, v.cut}; F.clip2 = {b.x, b.y, b.z, v.cut}; }
  F.screen = {(float)w, (float)h, 1.f / w, 1.f / h};
  F.misc = {v.time, 0.30f, 0.93f, std::tan(v.fov / 2)};
  SDL_PushGPUVertexUniformData(cmd, 0, &F, sizeof F);
  SDL_PushGPUFragmentUniformData(cmd, 0, &F, sizeof F);

  const auto& P = m_->parts;
  auto visible = [&](const Part& p) {
    if (p.move == Move::Gas || p.move == Move::Spark) return false;
    if (p.muffler && v.openPipes) return false;
    if (v.movingOnly) return p.inside || p.mat.pattern == Wall;
    return true;
  };
  std::vector<Mat4> X(P.size());
  for (size_t i = 0; i < P.size(); i++) {
    X[i] = partTransform(P[i], v.theta, v.throttle, *m_);
    if (!P[i].stand) X[i] = v.shake * X[i];
  }
  auto drawPart = [&](SDL_GPURenderPass* rp, size_t i, bool solid = false) {
    const Part& p = P[i];
    DrawU d;
    d.model = X[i];
    d.color = {p.mat.color.x, p.mat.color.y, p.mat.color.z, p.mat.metal};
    d.mat = {p.mat.rough, (float)p.mat.pattern, p.shell && cutting && !v.movingOnly ? 1.f : 0.f, (int)i == v.hover ? 1.f : 0.f};
    if (p.mat.pattern == Wall) d.glow = kBlack ? Vec4{0.66f, 0.315f, 0.018f, 0} : kMgb ? Vec4{0.006f, 0.050f, 0.022f, 0} : kBa ? Vec4{0.006f, 0.032f, 0.150f, 0} : Vec4{0.012f, 0.012f, 0.012f, 0};   // stripe colour
    if (p.hot) d.glow = {0, 0, 0, clampf((v.exhaustK - 880) / 330, 0, per(1.f, 0.22f, 0.22f, 0.5f, 0.3f))};   // thick iron only gets to a dull red
    auto go = [&] {
      SDL_PushGPUVertexUniformData(cmd, 1, &d, sizeof d);
      SDL_PushGPUFragmentUniformData(cmd, 1, &d, sizeof d);
      if (solid) SDL_DrawGPUIndexedPrimitives(rp, p.sCount, 1, p.sFirst, (Sint32)p.sBase, 0);
      else SDL_DrawGPUIndexedPrimitives(rp, p.count, 1, p.first, (Sint32)p.base, 0);
    };
    go();
    if (kClk && d.mat.z > 0.5f) { d.mat.z = 2; go(); }           // what's left of the near side, beyond the second plane
  };
  auto bindGeo = [&](SDL_GPURenderPass* rp) {
    SDL_GPUBufferBinding vb{vb_, 0}, ib{ib_, 0};
    SDL_BindGPUVertexBuffers(rp, 0, &vb, 1);
    SDL_BindGPUIndexBuffer(rp, &ib, SDL_GPU_INDEXELEMENTSIZE_32BIT);
  };
  auto depthT = [](SDL_GPUTexture* t) {
    SDL_GPUDepthStencilTargetInfo d{};
    d.texture = t; d.clear_depth = 1; d.load_op = SDL_GPU_LOADOP_CLEAR; d.store_op = SDL_GPU_STOREOP_STORE;
    d.stencil_load_op = SDL_GPU_LOADOP_CLEAR; d.stencil_store_op = SDL_GPU_STOREOP_DONT_CARE; d.clear_stencil = 128; d.cycle = true;
    return d;
  };
  auto colorT = [](SDL_GPUTexture* t, bool clear = true) {
    SDL_GPUColorTargetInfo c{};
    c.texture = t; c.load_op = clear ? SDL_GPU_LOADOP_CLEAR : SDL_GPU_LOADOP_LOAD; c.store_op = SDL_GPU_STOREOP_STORE; c.cycle = clear;
    return c;
  };

  { auto d = depthT(shadow_);
    auto* rp = SDL_BeginGPURenderPass(cmd, nullptr, 0, &d);
    SDL_BindGPUGraphicsPipeline(rp, pShadow_); bindGeo(rp);
    for (size_t i = 0; i < P.size(); i++) if (visible(P[i]) && P[i].mat.pattern != Wall) drawPart(rp, i);
    SDL_EndGPURenderPass(rp); }
  { auto c = colorT(pre_); auto d = depthT(preD_);
    auto* rp = SDL_BeginGPURenderPass(cmd, &c, 1, &d);
    SDL_BindGPUGraphicsPipeline(rp, pPre_); bindGeo(rp);
    for (size_t i = 0; i < P.size(); i++) if (visible(P[i])) drawPart(rp, i);
    SDL_EndGPURenderPass(rp); }
  auto full = [&](SDL_GPUGraphicsPipeline* p, SDL_GPUColorTargetInfo c, std::vector<SDL_GPUTextureSamplerBinding> t) {
    auto* rp = SDL_BeginGPURenderPass(cmd, &c, 1, nullptr);
    SDL_BindGPUGraphicsPipeline(rp, p);
    SDL_BindGPUFragmentSamplers(rp, 0, t.data(), (Uint32)t.size());
    SDL_DrawGPUPrimitives(rp, 3, 1, 0, 0);
    SDL_EndGPURenderPass(rp);
  };
  full(pAO_, colorT(ao_), {{pre_, sPt_}});
  full(pBlur_, colorT(ao2_), {{ao_, sLin_}, {pre_, sPt_}});

  { auto c = colorT(msaa_); c.store_op = SDL_GPU_STOREOP_RESOLVE; c.resolve_texture = hdr_; c.cycle_resolve_texture = true;
    auto d = depthT(msaaD_); d.store_op = SDL_GPU_STOREOP_DONT_CARE;
    auto* rp = SDL_BeginGPURenderPass(cmd, &c, 1, &d);
    SDL_GPUTextureSamplerBinding tb[3] = {{shadow_, sCmp_}, {ao2_, sLin_}, {decal_, sMip_}};
    SDL_BindGPUGraphicsPipeline(rp, pMain_); bindGeo(rp); SDL_BindGPUFragmentSamplers(rp, 0, tb, 3);
    SDL_SetGPUStencilReference(rp, 128);
    for (size_t i = 0; i < P.size(); i++) if (visible(P[i]) && !P[i].hot) drawPart(rp, i);
    SDL_BindGPUGraphicsPipeline(rp, pHot_); SDL_BindGPUFragmentSamplers(rp, 0, tb, 2);
    for (size_t i = 0; i < P.size(); i++) if (visible(P[i]) && P[i].hot) drawPart(rp, i);
    if (kClk && cutting && !v.movingOnly) {
      const Mat4 R = RX(v.roll);
      const float eA = dot(v.eye, v.sawA()) - v.cut, eB = dot(v.eye, v.sawB()) - v.cut, r2 = 1.41421356f;
      for (size_t i = 0; i < P.size(); i++) {
        const Part& p = P[i];
        if (!p.shell || p.noCap || !visible(p)) continue;
        SDL_BindGPUGraphicsPipeline(rp, pCount_); bindGeo(rp);
        drawPart(rp, i, true);
        const Vec3 lo = p.mesh.lo - Vec3{0.02f, 0.02f, 0.02f}, hi = p.mesh.hi + Vec3{0.02f, 0.02f, 0.02f};
        auto cap = [&](Vec3 o, Vec3 u, Vec3 w, Vec3 n) {
          SDL_BindGPUGraphicsPipeline(rp, pCap_); SDL_BindGPUFragmentSamplers(rp, 0, tb, 1);
          o = mulD(R, o); u = mulD(R, u); w = mulD(R, w); n = mulD(R, n);
          CapU cu{{o.x, o.y, o.z, 0}, {u.x, u.y, u.z, 0}, {w.x, w.y, w.z, 0}, {n.x, n.y, n.z, 0}};
          DrawU du; du.color = {p.mat.cut.x, p.mat.cut.y, p.mat.cut.z, 0};
          SDL_PushGPUVertexUniformData(cmd, 1, &cu, sizeof cu); SDL_PushGPUFragmentUniformData(cmd, 1, &du, sizeof du);
          SDL_DrawGPUPrimitives(rp, 6, 1, 0, 0);
        };
        const float yMeet = v.cut - r2 * v.cut;                  // height where the two planes meet
        auto flat = [&] { if (lo.y < yMeet) cap({lo.x, lo.y, v.cut}, {hi.x - lo.x, 0, 0}, {0, yMeet - lo.y, 0}, {0, 0, 1}); };
        auto slope = [&] { if (hi.z > v.cut) cap({lo.x, yMeet, v.cut}, {hi.x - lo.x, 0, 0}, {0, hi.z - v.cut, hi.z - v.cut}, {0, -0.7071f, 0.7071f}); };
        // the face you can see first, so the other can't be painted over it
        if (eA > 0) { flat(); slope(); } else { slope(); flat(); }
        (void)eB;
      }
    }
    if (!kClk && cutting && !v.movingOnly && v.eye.z > v.cut) {
      for (size_t i = 0; i < P.size(); i++) {
        const Part& p = P[i];
        if (!p.shell || !visible(p) || p.mesh.hi.z < v.cut - 0.004f || p.mesh.lo.z > v.cut + 0.004f) {
          if (!(p.move == Move::Alternator && p.shell)) continue;
        }
        if (!p.shell || p.noCap || !visible(p)) continue;
        SDL_BindGPUGraphicsPipeline(rp, pCount_); bindGeo(rp);
        drawPart(rp, i, true);
        SDL_BindGPUGraphicsPipeline(rp, pCap_); SDL_BindGPUFragmentSamplers(rp, 0, tb, 1);
        Vec2 lo{p.mesh.lo.x - 0.02f, p.mesh.lo.y - 0.02f}, hi{p.mesh.hi.x + 0.02f, p.mesh.hi.y + 0.02f};
        if (p.move == Move::Alternator) lo = {0.2f, -0.05f}, hi = {0.5f, 0.25f};
        CapU cu{{lo.x, lo.y, v.cut, 0}, {hi.x - lo.x, 0, 0, 0}, {0, hi.y - lo.y, 0, 0}, {0, 0, 1, 0}};
        DrawU du; du.color = {p.mat.cut.x, p.mat.cut.y, p.mat.cut.z, 0};
        SDL_PushGPUVertexUniformData(cmd, 1, &cu, sizeof cu); SDL_PushGPUFragmentUniformData(cmd, 1, &du, sizeof du);
        SDL_DrawGPUPrimitives(rp, 6, 1, 0, 0);
      }
    }
    // what's in each cylinder: fresh charge, fire, burnt gas
    if ((cutting && v.cut < 0.06f) || v.movingOnly) {
      SDL_BindGPUGraphicsPipeline(rp, pGas_); bindGeo(rp);
      for (size_t i = 0; i < P.size(); i++) {
        const Part& p = P[i];
        if (p.move != Move::Gas && p.move != Move::Spark) continue;
        double cyc = std::fmod(v.theta - sim::kFireAt[p.idx] + 1440, 720.0);
        DrawU d; d.model = X[i]; d.mat = {0, (float)p.mat.pattern, 0, 0};
        float c2 = (float)cyc;
        if (p.move == Move::Spark) {
          float a = c2 - 692;       // ignition, about 28 degrees early
          if (!v.firing || a < 0 || a > 14) continue;
          d.glow = {3.0f, 4.2f, 9.0f, 1.6f * (1 - a / 14)};
        } else if (c2 > 700 || c2 < 130) {
          float a = c2 > 700 ? c2 - 720 : c2, k = v.firing ? clampf((a + 20) / 26, 0, 1) * std::exp(-std::max(0.f, a - 12) / 42) : 0;
          Vec3 g = lerp({2.2f, 0.30f, 0.03f}, {7.0f, 2.7f, 0.55f}, clampf(k * 1.1f - 0.1f, 0, 1));
          d.glow = {g.x, g.y, g.z, k * 1.5f * v.glowGas}; d.color = {0.30f, 0.16f, 0.08f, 0.16f + 0.16f * k};
        } else if (c2 < 368) d.color = {0.23f, 0.17f, 0.13f, 0.34f};
        else {
          float dens = c2 < 560 ? clampf((c2 - 368) / 120, 0, 1) * 0.24f : 0.24f + 0.34f * clampf((c2 - 560) / 140, 0, 1);
          d.color = {0.16f, 0.38f, 0.62f, dens};
        }
        if ((kWhite || kMgb || kClk || kBa) && v.movingOnly) d.color.w = 1 - std::pow(1 - d.color.w, kWhite ? 6.f : 3.5f);      // the tint has to hold its own against a pale wall
        SDL_PushGPUVertexUniformData(cmd, 1, &d, sizeof d); SDL_PushGPUFragmentUniformData(cmd, 1, &d, sizeof d);
        SDL_DrawGPUIndexedPrimitives(rp, p.count, 1, p.first, (Sint32)p.base, 0);
      }
    }
    SDL_EndGPURenderPass(rp); }

  SDL_GPUTexture* src = hdr_;
  for (int i = 0; i < 5; i++) {
    Vec4 u{0.5f / std::max(1, w >> i), 0.5f / std::max(1, h >> i), i == 0 ? 1.f : 0.f, 0};
    SDL_PushGPUFragmentUniformData(cmd, 0, &u, sizeof u);
    full(pDown_, colorT(bloom_[i]), {{src, sLin_}});
    src = bloom_[i];
  }
  for (int i = 4; i > 0; i--) {
    Vec4 u{1.f / std::max(1, w >> (i + 1)), 1.f / std::max(1, h >> (i + 1)), 0.8f, 0};
    SDL_PushGPUFragmentUniformData(cmd, 0, &u, sizeof u);
    full(pUp_, colorT(bloom_[i - 1], false), {{bloom_[i], sLin_}});
  }
  SDL_PushGPUFragmentUniformData(cmd, 0, &F, sizeof F);
  { auto c = colorT(out);  c.cycle = false;
    auto* rp = SDL_BeginGPURenderPass(cmd, &c, 1, nullptr);
    SDL_GPUTextureSamplerBinding tb[2] = {{hdr_, sLin_}, {bloom_[0], sLin_}};
    SDL_BindGPUGraphicsPipeline(rp, pFinal_); SDL_BindGPUFragmentSamplers(rp, 0, tb, 2);
    SDL_DrawGPUPrimitives(rp, 3, 1, 0, 0);
    if (!ui.empty() && atlas_) {
      Vec4 u{1.f / w, 1.f / h, 0, 0};
      SDL_PushGPUVertexUniformData(cmd, 0, &u, sizeof u);
      SDL_BindGPUGraphicsPipeline(rp, pUI_);
      SDL_BindGPUVertexStorageBuffers(rp, 0, &uib_, 1);
      SDL_GPUTextureSamplerBinding a{atlas_, sLin_};
      SDL_BindGPUFragmentSamplers(rp, 0, &a, 1);
      SDL_DrawGPUPrimitives(rp, 6, (Uint32)std::min(ui.size(), (size_t)kMaxUI), 0, 0);
    }
    SDL_EndGPURenderPass(rp); }
}

bool Renderer::frame(const View& v, const std::vector<UIItem>& ui) {
  auto* cmd = SDL_AcquireGPUCommandBuffer(dev_);
  if (!cmd) return false;
  SDL_GPUTexture* sw = nullptr; Uint32 w = 0, h = 0;
  if (!SDL_WaitAndAcquireGPUSwapchainTexture(cmd, win_, &sw, &w, &h) || !sw) { SDL_SubmitGPUCommandBuffer(cmd); return false; }
  draw(cmd, sw, (int)w, (int)h, v, ui);
  return SDL_SubmitGPUCommandBuffer(cmd);
}

bool Renderer::shot(const View& v, const std::vector<UIItem>& ui, int w, int h, const std::string& png) {
  auto* t = tex(outF_, w, h, SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER);
  auto* cmd = SDL_AcquireGPUCommandBuffer(dev_);
  draw(cmd, t, w, h, v, ui);
  SDL_GPUTransferBufferCreateInfo tc{SDL_GPU_TRANSFERBUFFERUSAGE_DOWNLOAD, (Uint32)(w * h * 4), 0};
  auto* tb = SDL_CreateGPUTransferBuffer(dev_, &tc);
  auto* cp = SDL_BeginGPUCopyPass(cmd);
  SDL_GPUTextureRegion r{}; r.texture = t; r.w = w; r.h = h; r.d = 1;
  SDL_GPUTextureTransferInfo ti{tb, 0, (Uint32)w, (Uint32)h};
  SDL_DownloadFromGPUTexture(cp, &r, &ti);
  SDL_EndGPUCopyPass(cp);
  auto* fence = SDL_SubmitGPUCommandBufferAndAcquireFence(cmd);
  SDL_WaitForGPUFences(dev_, true, &fence, 1);
  SDL_ReleaseGPUFence(dev_, fence);
  void* px = SDL_MapGPUTransferBuffer(dev_, tb, false);
  bool bgra = outF_ == SDL_GPU_TEXTUREFORMAT_B8G8R8A8_UNORM;
  SDL_Surface* su = SDL_CreateSurfaceFrom(w, h, bgra ? SDL_PIXELFORMAT_XRGB8888 : SDL_PIXELFORMAT_XBGR8888, px, w * 4);
  bool ok = SDL_SavePNG(su, png.c_str());
  SDL_DestroySurface(su);
  SDL_UnmapGPUTransferBuffer(dev_, tb);
  SDL_ReleaseGPUTransferBuffer(dev_, tb); SDL_ReleaseGPUTexture(dev_, t);
  return ok;
}
