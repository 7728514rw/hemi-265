#!/bin/bash
# Copyright (c) 2026 Holdfast Maintenance. All rights reserved. See LICENSE.
# Builds "Hemi 265.app" into ./build, "Hemi 245.app" with: ./build.sh 245
# or the 265 on a black background, "Hemi 265 Black.app", with: ./build.sh black
# or in a plain white room, "Hemi 265 White.app", with: ./build.sh white
# The other engines: ./build.sh mgb makes "MGB GT 1800.app", ./build.sh clk makes "CLK 240 V6.app"
# and ./build.sh ba makes "BA Falcon E-Gas.app".
# Add --install to also copy it to /Applications and open it.
# Needs Xcode and SDL3 (brew install sdl3).
set -euo pipefail
cd "$(dirname "$0")"
CI=265; if [[ "${1:-}" == 245 || "${1:-}" == 265 || "${1:-}" == mgb || "${1:-}" == clk || "${1:-}" == ba ]]; then CI=$1; shift; fi
TAG=""; if [[ "${1:-}" == black ]]; then TAG=Black; shift; elif [[ "${1:-}" == white ]]; then TAG=White; shift; fi
APP="Hemi $CI${TAG:+ $TAG}"; EXE="Hemi$CI$TAG"; ID="au.hemi$CI$(tr A-Z a-z <<<"$TAG")"
[[ $CI == mgb ]] && { APP="MGB GT 1800"; EXE=MGBGT1800; ID=au.mgbgt1800; }
[[ $CI == clk ]] && { APP="CLK 240 V6"; EXE=CLK240V6; ID=au.clk240v6; }
[[ $CI == ba ]] && { APP="BA Falcon E-Gas"; EXE=BAFalconEGas; ID=au.bafalconegas; }
OUT="build/$APP.app"; OBJ="build/obj$CI$TAG"; ICON="build/AppIcon$CI$TAG"
SDL="$(brew --prefix sdl3)"
# Use the SDK that belongs to the compiler; mixing the two fails at the link step.
export SDKROOT="$(xcode-select -p)/Platforms/MacOSX.platform/Developer/SDKs/MacOSX.sdk"
[[ -d "$SDKROOT" ]] || SDKROOT="$(xcrun --show-sdk-path)"
FLAGS=(-std=c++20 -O3 -Wall -I"$SDL/include" -Wno-overriding-deployment-version)
[[ $CI == 245 ]] && FLAGS+=(-DHEMI245)
[[ $CI == mgb ]] && FLAGS+=(-DENGINE_MGB)
[[ $CI == clk ]] && FLAGS+=(-DENGINE_CLK)
[[ $CI == ba ]] && FLAGS+=(-DENGINE_BA)
[[ -n $TAG ]] && FLAGS+=(-DHEMI_$(tr a-z A-Z <<<"$TAG"))
FRAME=(-framework CoreText -framework CoreGraphics -framework CoreFoundation)
mkdir -p "$OBJ"
echo "compiling..."
pids=()
PARTS=(main engine_sim mesh model model_mgb model_clk model_ba render text)          # only one of the four models has anything in it
for f in "${PARTS[@]}"; do
  xcrun clang++ "${FLAGS[@]}" $([[ $f == engine_sim ]] && echo -ffast-math) -c "src/$f.cpp" -o "$OBJ/$f.o" & pids+=($!)
done
for p in "${pids[@]}"; do wait "$p"; done

rm -rf "$OUT"
mkdir -p "$OUT/Contents/MacOS" "$OUT/Contents/Resources" "$OUT/Contents/Frameworks"
xcrun clang++ "$OBJ"/{main,engine_sim,mesh,model,model_mgb,model_clk,model_ba,render,text}.o -L"$SDL/lib" -lSDL3 "${FRAME[@]}" -Wl,-rpath,@executable_path/../Frameworks -Wl,-w -o "$OUT/Contents/MacOS/$EXE"
cp -L "$SDL/lib/libSDL3.0.dylib" "$OUT/Contents/Frameworks/"
chmod u+w "$OUT/Contents/Frameworks/libSDL3.0.dylib"
install_name_tool -id @rpath/libSDL3.0.dylib "$OUT/Contents/Frameworks/libSDL3.0.dylib" 2>/dev/null
OLD="$(otool -L "$OUT/Contents/MacOS/$EXE" | awk '/libSDL3/{print $1}')"
install_name_tool -change "$OLD" @rpath/libSDL3.0.dylib "$OUT/Contents/MacOS/$EXE" 2>/dev/null
sed -e "s/Hemi 265/$APP/; s/au.hemi265/$ID/; s/Hemi265/$EXE/" Info.plist > "$OUT/Contents/Info.plist"; cp src/shaders.metal "$OUT/Contents/Resources/"

if [[ ! -f "$ICON.icns" || tools/icon.cpp -nt "$ICON.icns" ]]; then
  echo "icon..."
  xcrun clang++ "${FLAGS[@]}" tools/icon.cpp "$OBJ"/{engine_sim,mesh,model,model_mgb,model_clk,model_ba,render,text}.o -L"$SDL/lib" -lSDL3 "${FRAME[@]}" -Wl,-w -o "$OBJ/icon"
  "$OBJ/icon" "$ICON-raw.png" 2>/dev/null
  swift tools/round-icon.swift "$ICON-raw.png" "$ICON-1024.png"
  rm -rf "$ICON.iconset"; mkdir "$ICON.iconset"
  for s in 16 32 128 256 512; do
    sips -z $s $s "$ICON-1024.png" --out "$ICON.iconset/icon_${s}x${s}.png" >/dev/null
    sips -z $((s*2)) $((s*2)) "$ICON-1024.png" --out "$ICON.iconset/icon_${s}x${s}@2x.png" >/dev/null
  done
  iconutil -c icns "$ICON.iconset" -o "$ICON.icns"
fi
cp "$ICON.icns" "$OUT/Contents/Resources/AppIcon.icns"
codesign --force --deep -s - "$OUT" 2>/dev/null
echo "built $OUT"

if [[ "${1:-}" == "--install" ]]; then
  DEST="/Applications/$APP.app"
  rm -rf "$DEST"; cp -R "$OUT" "$DEST"
  echo "installed $DEST"
  open "$DEST"
fi
