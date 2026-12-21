#!/usr/bin/env bash
# Run after deploy/build-native.sh in its activated build environment.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$(realpath ../../../..)
[[ $(uname -m) == x86_64 && $(uname -s) == Linux && ! -e /TICI ]]
unset OPENPILOT_PREFIX CEREAL_FAKE MSGQ_PREALLOC
work=$(mktemp -d)
queue=$(mktemp -d /dev/shm/msgq_cw-test-XXXXXXXX)
trap 'rm -f -- "$queue"/{carState,controlsState,deviceState} "$work"/{reader,replay,carState,controlsState,deviceState}; rmdir "$queue" "$work"' EXIT
capnp_include=$(python3 -c 'import capnproto; print(capnproto.INCLUDE_DIR)')
capnp_lib=$(python3 -c 'import capnproto; print(capnproto.LIB_DIR)')
cereal="$root/openpilot/cereal"
flags=(-std=c++17 -I"$root" -I"$root/openpilot" -I"$cereal/gen/cpp" -I"$capnp_include")
"${CXX:-c++}" "${flags[@]}" \
  integration-tests/replay.cpp "$cereal/libsocketmaster.a" "$root/msgq_repo/libmsgq.a" \
  "$cereal/libcereal.a" "$capnp_lib/libcapnp.a" "$capnp_lib/libkj.a" -pthread -o "$work/replay"
"${CXX:-c++}" "${flags[@]}" -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie \
  integration-tests/reader.cpp crates/cereal-bridge/native/cw_shim.cpp \
  "$cereal/libcereal.a" "$capnp_lib/libcapnp.a" "$capnp_lib/libkj.a" -o "$work/reader"
cargo build -p cereal-bridge --locked --example spike
probe="${CARGO_TARGET_DIR:-target}/debug/examples/spike"
timeout 5s "$probe"
export OPENPILOT_PREFIX="${queue##*/msgq_}"
export SIMULATION=1
cargo test -p cereal-bridge --locked native::tests
[[ -z "$(ls -A "$queue")" ]]
ln -s "$work/nonexistent" "$queue/carState"
timeout 5s "$probe"
[[ ! -e "$work/nonexistent" ]]
unlink "$queue/carState"
(cd "$work" && timeout 5s ./replay)
rm -f -- "$queue"/{carState,controlsState,deviceState}
(cd "$work" && ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 timeout 15s ./reader)
timeout 30s env -u VIRTUAL_ENV -u PYTHONPATH PATH=/nonexistent "$probe" "$work"
ldd "$probe"
