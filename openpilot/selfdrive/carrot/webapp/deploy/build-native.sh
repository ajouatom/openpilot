#!/usr/bin/env bash
# Build the isolated subscription candidate or the full PC replay test dependencies.
set -euo pipefail

arch=$(uname -m)
if [[ $(uname -s) != Linux || -e /TICI || -e /AGNOS ]]; then
  echo "Build only on an isolated Linux host." >&2
  exit 1
fi

cd "$(dirname "${BASH_SOURCE[0]}")/../../../../.."
if [[ $# == 1 && $1 == --candidate ]]; then
  # The locked Python shim downloads a second, platform-specific wheel.
  # Pin that payload directly and build only the sources used by this ABI.
  case "$arch" in
    x86_64) sha=f953c5708bfb23361b58cf7d8c213069df00d643bee3f7091269512cef6ce8e2 ;;
    aarch64) sha=dc5701bf52df5bea1e9d4223c59499c9c58bd8561e35a547fac64d3ec4cb929d ;;
    *) echo "Unsupported native architecture: $arch" >&2; exit 1 ;;
  esac
  app="$PWD/openpilot/selfdrive/carrot/webapp"
  out="$app/out/native"
  gen="$out/cereal/gen/cpp"
  mkdir -p "$gen"
  python3 - <<'PY'
import tomllib
with open("uv.lock", "rb") as f:
    package = next(p for p in tomllib.load(f)["package"] if p["name"] == "capnproto")
if package["version"] != "1.0.1" or not package["source"]["git"].endswith("#05582563f2fdf6638a550fef61b129a2fb288d05"):
    raise SystemExit("Review the candidate's Cap'n Proto wheel hashes against uv.lock")
PY
  python3 -m venv --without-pip "$out/venv"
  release=https://github.com/commaai/dependencies/releases/download/capnproto/v1.0.1
  python3 -m pip --python "$out/venv" install --no-deps --no-index --require-hashes --force-reinstall -r /dev/stdin <<EOF
$release/capnproto-1.0.1-py3-none-linux_$arch.whl --hash=sha256:$sha
EOF
  source "$out/venv/bin/activate"
  include=$(python3 -c 'import capnproto; print(capnproto.INCLUDE_DIR)')
  lib=$(python3 -c 'import capnproto; print(capnproto.LIB_DIR)')
  cereal=openpilot/cereal
  car=opendbc_repo/opendbc/car
  python3 "$cereal/services.py" > "$out/cereal/services.h"
  capnpc --src-prefix="$cereal" --src-prefix="$car" --import-path="$car" \
    "$cereal"/{log,deprecated,custom}.capnp "$car/car.capnp" -o "c++:$gen"

  cxx=("${CXX:-c++}" -std=c++17 -O2 -fPIC -I"$out" -I"$gen" -I"$include" -Imsgq_repo -Iopenpilot)
  "${cxx[@]}" -c msgq_repo/msgq/msgq.cc -o "$out/msgq.o"
  ar rcs "$out/libmsgq.a" "$out/msgq.o"
  objects=()
  for schema in log deprecated custom car; do
    "${cxx[@]}" -c "$gen/$schema.capnp.c++" -o "$out/$schema.o"
    objects+=("$out/$schema.o")
  done
  ar rcs "$out/libcereal.a" "${objects[@]}"
  # The publisher is a test fixture only. The package never includes it.
  "${cxx[@]}" "$app/integration-tests/publisher.cpp" "$out/libmsgq.a" "$out/libcereal.a" \
    "$lib/libcapnp.a" "$lib/libkj.a" -pthread -o "$out/publisher"
  exit 0
fi

if [[ $# != 0 || $arch != x86_64 ]]; then
  echo "Usage: build-native.sh [--candidate] (full replay tests require x86_64)" >&2
  exit 1
fi
export PYTHONPATH="$PWD"
export SCONS_CACHE_DIR="${SCONS_CACHE_DIR:-$PWD/.venv/scons-cache}"
if [[ ! -x .venv/bin/python ]]; then
  uv venv --python /usr/bin/python3.12 .venv
fi
source .venv/bin/activate

# SConstruct imports these modules even for --minimal. Keep the locked hashes
# and Git revisions without installing the simulator or firmware toolchain.
packages=(
  scons cython setuptools numpy pycapnp cffi pycparser sympy mpmath
  comma-deps-acados comma-deps-json11 bzip2 capnproto eigen ffmpeg libjpeg
  libyuv ncurses zeromq zstd libusb libusb1 comma-deps-raylib bootstrap-icons imgui
  certifi charset-normalizer crcmod-plus idna msgpack pycryptodome requests
  tqdm urllib3 pillow zstandard
  aiohttp aiohappyeyeballs aiosignal attrs frozenlist multidict propcache typing-extensions yarl
)
uv export --frozen --no-dev --extra tools --no-editable --no-emit-project --no-emit-workspace \
  --no-header --no-annotate |
  awk -v names="${packages[*]}" '
    BEGIN { split(names, list); for (i in list) wanted[list[i]] = 1 }
    /^[^ ]/ { name = $1; sub(/==.*/, "", name); keep = name in wanted }
    keep { print }
  ' > .venv/bridge-requirements.txt

# These release branches move independently in the same repository. Fetch
# their locked commits together instead of resolving each through uv's shared
# Git cache. Leave all registry packages and their hashes exactly as exported.
install_bridge() (
  local work remote line name
  work=$(mktemp -d)
  trap 'rm -rf -- "$work"' EXIT
  remote=https://github.com/commaai/dependencies.git
  local -A pins=()
  local -a sources=()
  while IFS= read -r line; do
    if [[ $line == *" @ git+$remote@"* ]]; then
      if [[ ! $line =~ ^([a-z0-9_-]+)" @ git+$remote@"([0-9a-f]{40})"#subdirectory="([a-z0-9_-]+)$ ||
            ${BASH_REMATCH[1]} != "${BASH_REMATCH[3]}" ]]; then
        echo "Unexpected bridge dependency in uv export" >&2
        exit 1
      fi
      pins[${BASH_REMATCH[1]}]=${BASH_REMATCH[2]}
    else
      printf '%s\n' "$line"
    fi
  done < .venv/bridge-requirements.txt > "$work/registry.txt"
  if (( ${#pins[@]} )); then
    git init -q --bare "$work/repo"
    git -C "$work/repo" fetch -q --depth=1 --no-tags "$remote" "${pins[@]}"
    for name in "${!pins[@]}"; do
      git -C "$work/repo" archive "${pins[$name]}" -- "$name" | tar -x -C "$work"
      sources+=("$work/$name")
    done
  fi
  uv pip install --no-deps -r "$work/registry.txt" "${sources[@]}"
)
install_bridge
uv pip check

scons -j"$(nproc)" --minimal msgq_repo/libmsgq.a openpilot/cereal/libcereal.a \
  openpilot/cereal/libsocketmaster.a openpilot/cereal/services.h openpilot/common/libcommon.a \
  openpilot/tools/replay/replay
