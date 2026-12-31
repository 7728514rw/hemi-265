// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
#pragma once
#include <SDL3/SDL.h>
#include <string>
#include <vector>
#include "model.hpp"

struct UIItem { float rect[4], uv[4], color[4], par[4]; };

struct View {
  Vec3 eye{1.4f, 0.4f, -1.2f}, at{0, 0.12f, 0};
  float fov = rad(33);
  double theta = 0;
  float throttle = 0, cut = 1, exhaustK = 300, time = 0;
  bool movingOnly = false, openPipes = false, firing = false;
  Mat4 shake;
  int hover = -1;
  float glowGas = 1;
  float roll = 0;                       // the V6 turns on its stand for the cutaway
  // The saw takes away everything on the near side of both planes (the straight engines only have the first).
  Vec3 sawA() const { return mulD(RX(roll), {0, 0, 1}); }
  Vec3 sawB() const { return mulD(RX(roll), {0, -0.70710678f, 0.70710678f}); }
  bool sawnAway(Vec3 p) const { return kClk ? dot(p, sawA()) > cut && dot(p, sawB()) > cut : p.z > cut; }
};

class Renderer {
 public:
  bool init(SDL_Window* win, const std::string& shaderPath, Model& model);   // win may be null
  void setAtlas(const std::vector<uint8_t>& px, int w, int h);
  void setDecal(const std::vector<uint8_t>& px, int w, int h);
  bool frame(const View& v, const std::vector<UIItem>& ui);
  bool shot(const View& v, const std::vector<UIItem>& ui, int w, int h, const std::string& png);
  Mat4 lastViewProj;
  std::string error;

 private:
  void targets(int w, int h);
  void draw(SDL_GPUCommandBuffer* cmd, SDL_GPUTexture* out, int w, int h, const View& v, const std::vector<UIItem>& ui);
  SDL_GPUTexture* tex(SDL_GPUTextureFormat f, int w, int h, SDL_GPUTextureUsageFlags u, SDL_GPUSampleCount sc = SDL_GPU_SAMPLECOUNT_1, int mips = 1);
  SDL_GPUTexture* upload(const std::vector<uint8_t>& px, int w, int h, bool mips);
  SDL_GPUShader* shader(const char* fn, bool frag, int samplers, int uniforms, int storage = 0);

  SDL_GPUDevice* dev_ = nullptr;
  SDL_Window* win_ = nullptr;
  Model* m_ = nullptr;
  std::string src_;
  SDL_GPUBuffer *vb_ = nullptr, *ib_ = nullptr, *uib_ = nullptr;
  SDL_GPUTransferBuffer* uit_ = nullptr;
  SDL_GPUGraphicsPipeline *pShadow_{}, *pPre_{}, *pMain_{}, *pHot_{}, *pCount_{}, *pCap_{}, *pGas_{}, *pAO_{}, *pBlur_{}, *pDown_{}, *pUp_{}, *pFinal_{}, *pUI_{};
  SDL_GPUTexture *shadow_{}, *pre_{}, *preD_{}, *ao_{}, *ao2_{}, *msaa_{}, *msaaD_{}, *hdr_{}, *bloom_[5]{}, *atlas_{}, *decal_{};
  SDL_GPUSampler *sCmp_{}, *sLin_{}, *sPt_{}, *sMip_{};
  SDL_GPUTextureFormat outF_ = SDL_GPU_TEXTUREFORMAT_B8G8R8A8_UNORM;
  int w_ = 0, h_ = 0;
};
