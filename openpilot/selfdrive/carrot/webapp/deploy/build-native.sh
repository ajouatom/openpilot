#!/usr/bin/env bash
# Build the PC bridge test prerequisites in a disposable openpilot checkout.
set -euo pipefail

if [[ $(uname -s) != Linux || $(uname -m) != x86_64 || -e /TICI ]]; then
  echo "The cereal bridge check requires an x86_64 Linux PC." >&2
  exit 1
fi

cd "$(dirname "${BASH_SOURCE[0]}")/../../../../.."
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
)
uv export --frozen --no-dev --extra tools --no-editable --no-emit-project --no-emit-workspace \
  --no-header --no-annotate |
  awk -v names="${packages[*]}" '
    BEGIN { split(names, list); for (i in list) wanted[list[i]] = 1 }
    /^[^ ]/ { name = $1; sub(/==.*/, "", name); keep = name in wanted }
    keep { print }
  ' > .venv/bridge-requirements.txt
requirements=(--no-deps -r .venv/bridge-requirements.txt)
if ! uv pip install "${requirements[@]}"; then
  # Several locked revisions share one Git remote. Retry once with a fresh
  # cache and one download at a time, keeping every revision and hash pinned.
  UV_CONCURRENT_DOWNLOADS=1 uv pip install --no-cache "${requirements[@]}"
fi
uv pip check

scons -j"$(nproc)" --minimal msgq_repo/libmsgq.a openpilot/cereal/libcereal.a \
  openpilot/cereal/libsocketmaster.a openpilot/cereal/services.h openpilot/common/libcommon.a \
  openpilot/tools/replay/replay
