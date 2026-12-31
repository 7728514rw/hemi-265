// Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
// Which engine this build is. The 265 is the default; ./build.sh 245 defines HEMI245,
// ./build.sh mgb defines ENGINE_MGB (1973 MGB GT, 1.8), ./build.sh clk ENGINE_CLK (2004 CLK 240, 2.6 V6)
// and ./build.sh ba ENGINE_BA (2003 BA Falcon E-Gas, the 4.0 straight six on LPG).
// 245 figures come from the Chrysler Valiant L Series service manual, section 9-3A.
#pragma once
#ifdef HEMI245
constexpr bool k245 = true;
#else
constexpr bool k245 = false;
#endif
// ./build.sh black defines HEMI_BLACK: the same 265 in front of a black wall with yellow stripes.
#ifdef HEMI_BLACK
constexpr bool kBlack = true;
#else
constexpr bool kBlack = false;
#endif
// ./build.sh white defines HEMI_WHITE: the same 265 in a plain white room, no lettering or stripes.
#ifdef HEMI_WHITE
constexpr bool kWhite = true;
#else
constexpr bool kWhite = false;
#endif
template <class T> constexpr T either(T for265, T for245) { return k245 ? for245 : for265; }
#ifdef ENGINE_MGB
constexpr bool kMgb = true;
#else
constexpr bool kMgb = false;
#endif
#ifdef ENGINE_CLK
constexpr bool kClk = true;
#else
constexpr bool kClk = false;
#endif
#ifdef ENGINE_BA
constexpr bool kBa = true;
#else
constexpr bool kBa = false;
#endif
constexpr bool k265 = !k245 && !kMgb && !kClk && !kBa;
constexpr bool kModern = kClk || kBa;                 // computer controlled, one throttle, automatic gearbox
// One value per engine: 265, 245, MGB, CLK, BA Falcon. With only four, the Falcon shares the CLK's.
template <class T> constexpr T per(T h265, T h245, T mgb, T clk, T ba) { return kMgb ? mgb : kClk ? clk : kBa ? ba : k245 ? h245 : h265; }
template <class T> constexpr T per(T h265, T h245, T mgb, T clk) { return per(h265, h245, mgb, clk, clk); }
