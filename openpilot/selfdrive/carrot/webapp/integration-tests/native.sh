#!/usr/bin/env bash
# Run after deploy/build-native.sh in its activated build environment.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$(realpath ../../../..)
[[ $(uname -m) == x86_64 && $(uname -s) == Linux && ! -e /TICI ]]
unset OPENPILOT_PREFIX CEREAL_FAKE MSGQ_PREALLOC
work=$(mktemp -d)
queue=$(mktemp -d /dev/shm/msgq_cw-test-XXXXXXXX)
route=2026-01-01--00-00-00
segment="$work/$route--0"
mkdir "$segment"
trap 'rm -f -- "$queue"/{carState,controlsState,deviceState,liveParameters,roadCameraState,liveCalibration,uiDebug,selfdriveState,carrotMan,modelV2,radarState,carControl,longitudinalPlan,accelerometer,managerState,carrotNavi,carrotNaviMedia,pandaStates} "$work"/{reader,replay,publisher,navi_publisher,feed_publisher,carState,controlsState,deviceState} "$segment/rlog"; rmdir "$segment" "$queue" "$work"' EXIT
capnp_include=$(python3 -c 'import capnproto; print(capnproto.INCLUDE_DIR)')
capnp_lib=$(python3 -c 'import capnproto; print(capnproto.LIB_DIR)')
cereal="$root/openpilot/cereal"
flags=(-std=c++17 -I"$root" -I"$root/openpilot" -I"$cereal/gen/cpp" -I"$capnp_include")
build_writer() {
  "${CXX:-c++}" "${flags[@]}" "integration-tests/$1.cpp" \
    "$cereal/libsocketmaster.a" "$root/msgq_repo/libmsgq.a" "$cereal/libcereal.a" \
    "$capnp_lib/libcapnp.a" "$capnp_lib/libkj.a" -pthread -o "$work/$1"
}
build_writer replay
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
(cd "$work" && timeout 5s ./replay "$segment/rlog")
rm -f -- "$queue"/{carState,controlsState,deviceState}
(cd "$work" && ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 timeout 15s ./reader)
timeout 30s env -u VIRTUAL_ENV -u PYTHONPATH PATH=/nonexistent "$probe" "$work"
# Reuse the upstream replay executable, never the default queue or a vehicle log.
# ConsoleUI also subscribes to liveParameters; it exits on the probe's final q.
timeout 15s env -u VIRTUAL_ENV -u PYTHONPATH PATH=/nonexistent "$probe" --receive | (
  read -r signal
  [[ "$signal" == ready ]]
  timeout 15s env -u VIRTUAL_ENV -u PYTHONPATH PATH=/nonexistent TERM=xterm-256color LINES=40 COLUMNS=120 \
    "$root/openpilot/tools/replay/replay" --no-loop --no-vipc --no-cache \
    -a carState,controlsState,deviceState -d "$work" "$route" >/dev/null
)
ldd "$probe"

if [[ ${1:-} == --with-browser ]]; then
  rm -f -- "$queue"/{carState,controlsState,deviceState}
  build_writer publisher
  build_writer navi_publisher
  cargo build --locked -p cereal-bridge --bin carrot-collector --example navi_collector
  # Build the server separately. Its dependency only includes the Rust decoder.
  cargo build --locked -p carrot-web --example stream_host
  examples="${CARGO_TARGET_DIR:-target}/debug/examples"
  timeout 120s node web/scripts/stream-browser.mjs "$work/publisher" "$examples/../carrot-collector" "$examples/stream_host" \
    "$work/navi_publisher" "$examples/navi_collector"
  build_writer feed_publisher
  cargo build --locked -p cereal-bridge --example feed_forms
  # Every service gets a queue of its own here, so a directory of its own as well.
  feeds=$(mktemp -d /dev/shm/msgq_cw-test-XXXXXXXX)
  status=0
  OPENPILOT_PREFIX="${feeds##*/msgq_}" timeout 300s python3 integration-tests/feeds.py "$examples/feed_forms" \
    "$work/feed_publisher" "$examples/../carrot-collector" "$examples/stream_host" || status=$?
  rm -rf -- "$feeds"
  [[ $status == 0 ]]
fi
