# Sourced, not run. The compile settings of the device build, shared by
# device_build.sh (on the comma) and prebuilt_build.sh (GitHub's arm64 runner,
# at the same /data paths), so a prebuilt binary is compiled exactly the way
# the device itself would compile it.

# unzstd_stream: decompress stdin to stdout. AGNOS 20.8 dropped the zstd
# program, so no prebuilt runtime or bundle could be unpacked there (EV6,
# 2026-12-20); its Python environment has the zstandard module.
unzstd_stream() {
  if command -v zstd > /dev/null; then
    zstd -dcq -T0
    return
  fi
  local python
  for python in /usr/local/venv/bin/python3 python3; do
    "$python" -I -c 'import zstandard' 2> /dev/null || continue
    "$python" -I -c '
import sys, zstandard
zstandard.ZstdDecompressor().copy_stream(sys.stdin.buffer, sys.stdout.buffer)
'
    return
  done
  echo 'Neither zstd nor the Python zstandard module is installed' >&2
  return 127
}

# device_env ROOT SDK STORE: export the compiler, Cargo and SDK settings.
device_env() {
  local root=$1 sdk=$2 store=$3 directory
  export PATH="$sdk/rust/bin:$sdk/capnp/usr/bin:$PATH"
  export CARGO_HOME=$store/cargo-home CARGO_TARGET_DIR=$store/target CARGO_INCREMENTAL=0
  export CARGO_PROFILE_RELEASE_LTO=false CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16 CARGO_PROFILE_RELEASE_DEBUG=0
  export OPENPILOT_BUILD_STORE=$store
  if [[ -x /usr/bin/gcc ]]; then
    export CC=/usr/bin/gcc CXX=$root/rust/tools/device_cxx.sh AR=/usr/bin/ar RANLIB=/usr/bin/ranlib
    # Collect more often; generated code does not change.
    export CXXFLAGS='--param ggc-min-expand=20 --param ggc-min-heapsize=32768'
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=/usr/bin/aarch64-linux-gnu-gcc-13
  else
    # AGNOS 20.8 has clang 20 and binutils but no GCC. Crates that run bindgen
    # (ffmpeg-sys-next, encoderd) still need a libclang it does not ship, so
    # only rebuilds that leave them cached can finish; prebuilt covers the rest.
    CC=$(command -v clang-20 || command -v clang) || CC=/usr/bin/cc
    export CC CXX=$root/rust/tools/device_cxx.sh AR=/usr/bin/ar RANLIB=/usr/bin/ranlib CXXFLAGS=
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=$CC
  fi
  export HOST_CC=$CC HOST_CXX=$CXX HOST_AR=$AR HOST_RANLIB=$RANLIB
  export LIBCLANG_PATH=/usr/lib/llvm-18/lib OPENPILOT_CAPNP=$sdk/capnp/usr/bin/capnp
  export FFMPEG_DIR=$sdk/ffmpeg STARTUP_UI_RAYLIB_ROOT=$sdk/raylib OPENPILOT_ORT_ROOT=$sdk/ort
  export ENCODER_LIBYUV_LIB=$sdk/libyuv/lib LOCATIOND_EIGEN_INCLUDE=$sdk/eigen PARAMSD_EIGEN_INCLUDE=$sdk/eigen
  export OPENPILOT_OPENCV_ROOT=$sdk/opencv OPENPILOT_WEBCAM_OPENCV_ROOT=$sdk/opencv
  local link_dirs=("$sdk/capnp/usr/lib/aarch64-linux-gnu" "$sdk/ffmpeg/lib" "$sdk/opencv/install/lib")
  export LD_LIBRARY_PATH="$(IFS=:; echo "${link_dirs[*]}"):${LD_LIBRARY_PATH-}"
  RUSTFLAGS=
  for directory in "${link_dirs[@]}"; do
    RUSTFLAGS+=" -C link-arg=-Wl,-rpath-link,$directory"
  done
  export RUSTFLAGS
  # The cargo command, before -j and the arguments below. Crates come from the
  # SDK's vendor directory; no network is used.
  device_cargo=(cargo --config 'source.crates-io.replace-with="device-vendor"'
    --config "source.device-vendor.directory=\"$sdk/vendor\""
    build --manifest-path rust/Cargo.toml --locked --offline --release
    --message-format=json-render-diagnostics --target aarch64-unknown-linux-gnu)
}

# device_arguments ROOT: the packages, binaries and features of the build, one
# word per line (the runtime installer is no longer built).
device_arguments() {
  python3 -I -c '
import json, sys
args = json.load(open(sys.argv[1] + "/rust/ci/runtime/build-args.json"))
for i, value in enumerate(args):
  if value in ("--bin", "-p"):
    if args[i + 1] not in ("openpilot-runtime-install", "openpilot-runtime-installer"):
      print(value); print(args[i + 1])
  elif value == "--features":
    print(value); print(args[i + 1])
' "$1"
}

# device_binaries ROOT: the binaries the device installs into rust/bin.
device_binaries() {
  device_arguments "$1" | awk 'previous == "--bin" {print} {previous = $0}'
}
