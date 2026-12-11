#!/usr/bin/env bash
# Build libopenpilot-raylib.so for Android arm64 (the Jetlink app's phone HUD).
#
# raylib 6.0 (the API of comma-deps-raylib 6.0.0.1.post103: raylib.h, rlgl.h
# and raymath.h are byte-identical) with an off-screen EGL pbuffer platform and
# OpenGL ES 3, the GL version the cluster shaders are written for. JPEG on, as
# the comma's raylib: navigation media images can be JPEG.
#
# usage: build.sh <raylib-6.0 source dir> <output dir>
#   ANDROID_NDK_ROOT  NDK (default: newest under ~/Android/Sdk/ndk)
#   ANDROID_API       minimum API (default 29)
set -euo pipefail
SRC=$(realpath "${1:?raylib 6.0 source directory}")
OUT=$(realpath -m "${2:?output directory}")
HERE=$(dirname "$(realpath "$0")")
NDK=${ANDROID_NDK_ROOT:-$(ls -d "$HOME"/Android/Sdk/ndk/* | sort -V | tail -1)}
API=${ANDROID_API:-29}
CC="$NDK/toolchains/llvm/prebuilt/linux-x86_64/bin/aarch64-linux-android$API-clang"
grep -q '#define RAYLIB_VERSION  "6.0"' "$SRC/src/raylib.h"
mkdir -p "$OUT/lib" "$OUT/include" "$OUT/obj"
FLAGS=(-std=gnu99 -O2 -fPIC -fvisibility=default -Wno-unused-function
  -DGRAPHICS_API_OPENGL_ES3 -DSUPPORT_MODULE_RAUDIO=0 -D_GNU_SOURCE
  -DSUPPORT_FILEFORMAT_JPG=1
  -I"$SRC/src" -I"$SRC/src/external/glfw/include" -I"$HERE")
"$CC" "${FLAGS[@]}" -c "$HERE/rcore_pbuffer_unit.c" -o "$OUT/obj/rcore.o"
for module in rshapes rtextures rtext rmodels; do
  "$CC" "${FLAGS[@]}" -c "$SRC/src/$module.c" -o "$OUT/obj/$module.o"
done
"$CC" -shared -Wl,-Bsymbolic -Wl,-z,defs -Wl,-soname,libopenpilot-raylib.so \
  "$OUT"/obj/*.o -lEGL -lGLESv3 -llog -lm -ldl \
  -o "$OUT/lib/libopenpilot-raylib.so"
cp "$SRC/src/raylib.h" "$SRC/src/rlgl.h" "$SRC/src/raymath.h" "$OUT/include/"
sha256sum "$OUT/lib/libopenpilot-raylib.so"
