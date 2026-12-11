#!/usr/bin/env bash
# Packages the phone cluster HUD for the Jetlink Android app:
#   OUT/jniLibs/arm64-v8a/libcarrot_hud.so      (crates/cluster-phone)
#   OUT/jniLibs/arm64-v8a/libopenpilot-raylib.so (tools/android/raylib)
#   OUT/assets/cluster/openpilot/...             (fonts, icons, 3D model)
#   OUT/SHA256SUMS, OUT/SOURCE
# The app copies OUT into android/vendor/carrot-hud (its README there).
#
#   package.sh OUT [ANDROID_RAYLIB]
#
# ANDROID_RAYLIB is build.sh's output (default
# /home/fma1/rust/cache/raylib-android-arm64). Needs the NDK below.
set -euo pipefail
OUT=${1:?usage: package.sh OUT [ANDROID_RAYLIB]}
RAYLIB=${2:-/home/fma1/rust/cache/raylib-android-arm64}
HERE=$(cd "$(dirname "$0")" && pwd)
WORKSPACE=$(cd "$HERE/../../.." && pwd)   # rust/
ROOT=$(cd "$WORKSPACE/.." && pwd)         # repo root, holds openpilot/
NDK=${ANDROID_NDK_HOME:-$HOME/Android/Sdk/ndk/28.1.13356709}
BIN=$NDK/toolchains/llvm/prebuilt/linux-x86_64/bin
TARGET_DIR=${CARGO_TARGET_DIR:-/home/fma1/rust/cache/cargo-target-phone-hud}

export CC_aarch64_linux_android=$BIN/aarch64-linux-android29-clang
export CXX_aarch64_linux_android=$BIN/aarch64-linux-android29-clang++
export AR_aarch64_linux_android=$BIN/llvm-ar
export CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER=$BIN/aarch64-linux-android29-clang
export STARTUP_UI_RAYLIB_ROOT=$RAYLIB
export CARGO_TARGET_DIR=$TARGET_DIR
(cd "$WORKSPACE" && cargo build --release -p openpilot-cluster-phone --target aarch64-linux-android)

rm -rf "$OUT"
LIBS=$OUT/jniLibs/arm64-v8a
mkdir -p "$LIBS"
"$BIN/llvm-strip" --strip-unneeded -o "$LIBS/libcarrot_hud.so" \
  "$TARGET_DIR/aarch64-linux-android/release/libcarrot_hud.so"
"$BIN/llvm-strip" --strip-unneeded -o "$LIBS/libopenpilot-raylib.so" "$RAYLIB/lib/libopenpilot-raylib.so"

# What crates/cluster/src/renderer reads under its root.
assets=(
  openpilot/selfdrive/assets/fonts/KaiGenGothicKR-Bold.ttf
  openpilot/selfdrive/assets/fonts/JetBrainsMono-Medium.ttf
  openpilot/selfdrive/assets/icons_mici/carrot_cruse_gap_trimmed.png
  openpilot/selfdrive/assets/images/speed_bg.png
  openpilot/selfdrive/assets/images/traffic_red.png
  openpilot/selfdrive/assets/images/traffic_green.png
  openpilot/selfdrive/assets/icons_mici/carrot_wheel_org.png
  openpilot/selfdrive/assets/icons_mici/carrot_wheel_lane.png
  openpilot/selfdrive/assets/icons_mici/settings/network/wifi_strength_full.png
  openpilot/selfdrive/carrot/cluster/assets/images/tpms_toy_car.png
  openpilot/selfdrive/carrot/cluster/assets/models/cybertruck/cybertruck_cluster.obj
  openpilot/selfdrive/carrot/cluster/assets/models/cybertruck/cybertruck_cluster.mtl
  # P/R screens (renderer/gear): the EV6 fallback and the fingerprint families.
  openpilot/selfdrive/carrot/cluster/assets/models/ev6/ev6_cluster.obj
  openpilot/selfdrive/carrot/cluster/assets/models/ev6/ev6_cluster.mtl
  openpilot/selfdrive/carrot/cluster/assets/models/others/carnival_cluster.obj
  openpilot/selfdrive/carrot/cluster/assets/models/others/ev9_cluster.obj
  openpilot/selfdrive/carrot/cluster/assets/models/others/ioniq5_cluster.obj
  openpilot/selfdrive/carrot/cluster/assets/models/others/sportage_cluster.obj
  openpilot/selfdrive/carrot/cluster/assets/models/others/staria_cluster.obj
  openpilot/selfdrive/carrot/cluster/assets/models/others/tucson_cluster.obj
)
for asset in "${assets[@]}"; do
  mkdir -p "$OUT/assets/cluster/$(dirname "$asset")"
  cp "$ROOT/$asset" "$OUT/assets/cluster/$asset"
done

{
  echo "openpilot-rust $(git -C "$ROOT" rev-parse HEAD)$(git -C "$ROOT" diff --quiet HEAD -- rust openpilot || echo ' (modified)')"
  echo "raylib $(grep -o 'comma-deps-raylib[^"]*' "$WORKSPACE/tools/android/raylib/rcore_pbuffer_unit.c" | head -1), EGL pbuffer (tools/android/raylib)"
  echo "NDK $(basename "$NDK")"
} > "$OUT/SOURCE"
(cd "$OUT" && find jniLibs assets -type f | sort | xargs sha256sum > SHA256SUMS)
du -sh "$LIBS"/* "$OUT/assets"
echo "package.sh: $OUT"
