#!/usr/bin/env bash
# Follows carrot's system/manager/build.py: show the spinner, compile in place,
# retry with fewer jobs when memory runs out, show an error window on failure.
# A matching prebuilt replaces only the Cargo step. The offline path is self-contained.
set -uo pipefail

root=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)
cd "$root" || exit 1
# Avoid simultaneous staging from two launch attempts.
exec 9<rust || exit 1
flock -n 9 || { echo "Another install is still running or waiting on its failure screen" >&2; exit 1; }
head=$(git rev-parse HEAD) || exit 1
stamp=rust/.device-built
store=${OPENPILOT_BUILD_STORE:-/data/openpilot-build}
# AGNOS 20.8 has no zstd.
zstd=zstd
command -v zstd > /dev/null || zstd=$root/device-inputs/arm64/zstd
install_codec() {
  local library=rust/bin/lib/libx264.so.164
  [[ -f /AGNOS && ! -L rust/bin && -d rust/bin/lib && ! -L rust/bin/lib &&
     ! -e $library && ! -e /usr/lib/aarch64-linux-gnu/libx264.so.164 ]] || return 0
  install -m 644 device-inputs/arm64/libx264.so.164 "$library.tmp" && mv -f "$library.tmp" "$library"
}
# Git keeps four of the unpacked files as LFS pointers. The new Carrot Web runs Git
# without the comma's own settings, so git-lfs does not fill them in: coming back from
# carrot-wip, or an update there, leaves pointers. Unpack those again, and record all four
# as unchanged, or that web replaces them again and a plain git switch refuses to leave.
settle_files() {
  local carrot=openpilot/selfdrive/carrot stage=rust/bin/.restore name
  local -a files names=()
  files=($carrot/web/assets/alert_{camera,police}.svg $carrot/xiaoge/assets/{lane,v_asm_model}.onnx)
  [[ -f rust/bin/.assets ]] || return 0
  for name in "${files[@]}"; do (( $(stat -c %s "$name" 2> /dev/null || echo 0) >= 300 )) || names+=("$name"); done
  if (( ${#names[@]} )); then
    # They are at the front: tar stops there instead of reading the whole bundle.
    rm -rf $stage && mkdir $stage &&
      tar -x --occurrence=1 -C $stage "${names[@]/#/./}" < <(cat device-inputs/assets.tar.zst.* 2> /dev/null | "$zstd" -dc -T0 2> /dev/null) &&
      for name in "${names[@]}"; do mv -f "$stage/$name" "$name" || break; done
    rm -rf $stage
  fi
  # A refresh is not enough: Git takes another size for a change without reading the file.
  # Old dates: the comma may start on a clock before theirs, and Git would not trust the record.
  git diff-files --quiet -- "${files[@]}" || {
    touch -cd @1 "${files[@]}" &&
      timeout 60 git -c filter.lfs.process='git-lfs filter-process' -c filter.lfs.required=true update-index -- "${files[@]}"
  } || true
}
# Without these two nothing drives, whatever the stamps say.
models_there() { [[ -s rust/bin/driving-models/current.json && -s rust/bin/driver-models/current.json ]]; }
# The launcher does the same, but only after a build. A comma whose first
# install fails here must stay reachable.
enable_ssh() {
  [[ -f /AGNOS ]] || return 0
  local params=/data/params/d
  mkdir -p "$params" || return 0
  if [[ ! -f $params/GithubSshKeys && -r /usr/comma/setup_keys ]]; then
    printf openpilot > "$params/GithubUsername"
    cat /usr/comma/setup_keys > "$params/GithubSshKeys"
  fi
  [[ $(cat "$params/SshEnabled" 2>/dev/null) == 1 ]] || printf 1 > "$params/SshEnabled"
}
# This branch runs on AGNOS 20.8 only. Anywhere else, go back to what the comma
# ran before, ahead of unpacking anything. carrot-wip brings C3X and C4 to 20.8.
os_version=20.8-carrot-bt1
go_back() {
  local current from before
  current=$(git symbolic-ref -q --short HEAD)
  # One update can write several entries for HEAD (checkout -B, then reset --hard).
  before=$(git log -g --format=%H HEAD | grep -vxm1 "$head")
  # Not the status: grep ends first and git then dies of the closed pipe.
  [[ -n $before ]] || return 1
  from=$(git log -g --format='%H %gs' HEAD | sed "/^$head /!Q" |
         sed -n 's/^[^ ]* checkout: moving from \(.*\) to .*/\1/p' | grep -vxm1 "$current")
  if [[ -n $from && $from != "$current" ]] && git show-ref -q --verify "refs/heads/$from"; then
    git -c core.hooksPath=/dev/null switch -q "$from" && echo "$from"
  elif [[ -n $current ]]; then
    git -c core.hooksPath=/dev/null switch -q -C "$current" "$before" && echo "$current ${before:0:9}"
  else
    git -c core.hooksPath=/dev/null switch -q --detach "$before" && echo "${before:0:9}"
  fi
}
refuse_os() {
  local previous message="This version runs on AGNOS $os_version only. This comma has $(cat /VERSION)."
  if previous=$(go_back); then
    message+="

It was not installed. The comma went back to $previous and restarts in a minute."
  else
    message+="

There is no earlier version to go back to. Install carrot-wip first: it updates a C3X or C4 to that AGNOS. Then change to this branch.

Recovery: port 6999 or SSH"
  fi
  echo "$message" | tee /data/openpilot-install-refused.log
  python3 openpilot/selfdrive/carrot/recovery/server.py --port 6999 > /dev/null 2>&1 &
  if [[ -n $previous ]]; then
    PYTHONPATH=$root timeout 60 python3 openpilot/system/ui/text.py "$message" || sleep 20
    sudo -n reboot
  else
    PYTHONPATH=$root python3 openpilot/system/ui/text.py "$message"
  fi
  wait
  exit 1
}
ci=false
broken=
prebuilt=${OPENPILOT_PREBUILT:-1}
if [[ ${1:-} == --ci-prebuilt ]]; then
  [[ ! -e /AGNOS && $(uname -m) == aarch64 && -n ${OPENPILOT_BUILD_STORE:-} ]] || exit 2
  ci=true
elif [[ $# != 0 ]]; then
  exit 2
else
  enable_ssh
  [[ ! -f /AGNOS || $(cat /VERSION 2>/dev/null) == "$os_version" ]] || refuse_os
  # Carrot Web asks for this preparation and a reboot. It refuses another request
  # while this one is there.
  rm -f /data/rebuild_all.request || true
  # Git leaves one for each download that was cut off, and never reads or removes it.
  pgrep -x git > /dev/null || rm -f .git/objects/pack/tmp_pack_*
  # A trial that never reached manager initialization must not be retried.
  if [[ -e rust/.prebuilt-pending || -d rust/.prebuilt-previous || -d rust/.prebuilt-download ]]; then
    # It may only have lost power, so the same one gets a second start before
    # this deletes it and compiles.
    again=
    if [[ -e rust/.prebuilt-pending && ! -e rust/.prebuilt-again && -f $stamp && $(<"$stamp") == "$head" &&
          $(stat -c %i rust/bin) == "$(<rust/.prebuilt-pending)" ]]; then
      again=1
      touch rust/.prebuilt-again
    else
      # By commit and on disk: a compile cut off by the ignition must not lead back
      # to it, and an update must not be denied its own release.
      [[ ! -e rust/.prebuilt-pending || ! -f $stamp ]] || cp "$stamp" rust/.prebuilt-rejected
      rm -f rust/.prebuilt-again
    fi
    if [[ -f /AGNOS && -f rust/bin/.prebuilt-os && -f $stamp &&
          ! -e rust/.prebuilt-pending && -d rust/.prebuilt-previous ]]; then
      # The manager acknowledged startup. Retire only the confirmed overlay backup.
      bash rust/tools/device_cleanup.sh confirmed "$root" "${OPENPILOT_BUILD_STORE:-/data/openpilot-build}" ||
        echo 'Previous overlay cleanup skipped' >&2
    fi
    [[ -n $again ]] || python3 -I rust/tools/device_prebuilt.py recover ||
      broken='Could not go back to the previous executables'
  fi
  settle_files
  if [[ -z $broken ]] && install_codec && models_there && [[ -x rust/bin/openpilot-launch && -f $stamp && $(<"$stamp") == "$head" ]]; then
    if [[ ! -f rust/bin/.prebuilt-os && $prebuilt != local ]] ||
       [[ ( $prebuilt == 1 || $prebuilt == local ) && -f /VERSION && -f rust/bin/.prebuilt-os &&
          $(<rust/bin/.prebuilt-os) == "$(< /VERSION)" ]]; then
      exit 0
    fi
  fi
fi

# Earlier builds hid the unpacked models with skip-worktree. Git then refused
# to switch to any branch where those files differ, such as the original
# carrot branch ("not uptodate. Cannot merge"), so the device stayed here.
hidden=$(git ls-files -v | sed -n 's/^S //p')
if [[ -n $hidden ]]; then
  printf '%s\n' "$hidden" | xargs -d '\n' git update-index --no-skip-worktree --
  git update-index -q --refresh || true
fi

mkdir -p "$store" || exit 1
log=$store/build.log
: > "$log"
# Seconds since boot, not the wall clock: the clock jumps months forward
# while a build runs on a comma that booted on its RTC's date, which made
# "Build complete in 10261201s".
uptime_s() { cut -d. -f1 /proc/uptime; }
started=$(uptime_s)
export LD_LIBRARY_PATH="$root/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

ui=
feeder=
recovery=
# The spinner reads its text only between frames, after it has the display.
# Writing to it directly stopped the whole build where the display never came
# up or stalled (C3X lite: comma logo, idle CPUs, 6999 answering): the pipe
# filled and cargo's output with it. Lines go to a file and tail feeds them,
# so only tail waits on the spinner.
status_file=$store/spinner.status
stop_ui() {
  [[ -n $feeder ]] && kill "$feeder" 2>/dev/null
  [[ -n $ui ]] && kill "$ui" 2>/dev/null
  [[ -n $recovery ]] && kill "$recovery" 2>/dev/null
  ui=
  feeder=
  recovery=
}
start_recovery() {
  [[ $ci == false && -z $recovery ]] || return 0
  if [[ -x rust/bin/openpilot-carrot-recovery ]]; then
    rust/bin/openpilot-carrot-recovery --port 6999 >> "$log" 2>&1 &
  else
    # Before the first unpack there is only carrot's standard-library server.
    python3 openpilot/selfdrive/carrot/recovery/server.py --port 6999 >> "$log" 2>&1 &
  fi
  recovery=$!
}
start_ui() {
  start_recovery
  [[ $ci == false && -z $ui && -x rust/bin/openpilot-spinner ]] || return 0
  local fifo=$store/spinner.fifo
  rm -f "$fifo" && mkfifo "$fifo" || return 0
  : > "$status_file"
  rust/bin/openpilot-spinner --source-root "$root" < "$fifo" >> "$log" 2>&1 &
  ui=$!
  tail -n +1 -F "$status_file" 2>/dev/null > "$fifo" &
  feeder=$!
}
status() {
  echo "[$(($(uptime_s) - started))s] $1" >> "$log"
  [[ -n $ui ]] && echo "$1" >> "$status_file"
}
fail() {
  status "$1"
  if $ci; then
    tail -n 80 "$log" >&2
    exit 1
  fi
  [[ -n $feeder ]] && kill "$feeder" 2>/dev/null
  [[ -n $ui ]] && kill "$ui" 2>/dev/null
  ui=
  feeder=
  local message="openpilot failed to install

$1

Log: $log
Recovery: port 6999 or SSH

$(tail -n 40 "$log")"
  { [[ -x rust/bin/openpilot-text-window ]] &&
      rust/bin/openpilot-text-window --source-root "$root" --text "$message"; } ||
    PYTHONPATH=$root python3 openpilot/system/ui/text.py "$message" >> "$log" 2>&1
  # Whatever became of the window, recovery stays until the reboot.
  if ! kill -0 "$recovery" 2>/dev/null; then
    python3 openpilot/selfdrive/carrot/recovery/server.py --port 6999 >> "$log" 2>&1 &
    recovery=$!
  fi
  wait "$recovery"
  stop_ui
  exit 1
}
trap stop_ui EXIT

set_cpu_limit() {
  # Compile at the full clock. Normal driving keeps its 1689 MHz cap.
  [[ -f /AGNOS ]] || return 0
  local policy limit
  for policy in 0 4; do
    policy=/sys/devices/system/cpu/cpufreq/policy$policy
    limit=$1
    [[ $limit == max ]] && limit=$(<"$policy/cpuinfo_max_freq")
    echo "$limit" | sudo -n tee "$policy/scaling_max_freq" > /dev/null
  done
}

# 6999's branch change and repair call rust/bin/openpilot-runtime-install. The
# runtime files ship the old packaged-runtime installer, which only stages a
# verified Rust package: until a first build finished, choosing carrot-wip
# there failed and the device stayed on this branch. Updates are plain Git.
install_update_helper() {
  [[ -d rust/bin && ! -L rust/bin ]] || return 0
  install -m 755 rust/tools/device_stage_update.sh rust/bin/openpilot-runtime-install || fail "Could not install update helper"
}
install_update_helper
start_ui
[[ -z $broken ]] || fail "$broken"
for core in 4 5 6 7; do
  [[ -f /AGNOS ]] && echo 1 | sudo -n tee "/sys/devices/system/cpu/cpu$core/online" > /dev/null
done
set_cpu_limit max
trap 'set_cpu_limit 1689600; stop_ui' EXIT

# Cargo compiles a unit again when one of its sources is newer than its last
# build. After an update the comma reboots on its RTC's date (late July on the
# cars logged) and this runs before the launcher moves the clock to the commit
# floor, so the checkout's files were months "in the future": units built
# before the clock caught up stayed older than their sources, and the next
# update compiled them again (Niro, 11/24: 145 crates for a change to one
# file, a retry at 4 jobs, about 25 minutes; the PHEV, its clock right, 5).
# Move the clock up to the newest of HEAD's commit time and the update's own
# writes before compiling; never back.
clock_floor() {
  [[ -f /AGNOS ]] || return 0
  local floor stamp file now
  floor=$(git show -s --format=%ct HEAD 2>/dev/null) || return 0
  for file in "$(git rev-parse --git-path index)" rust/Cargo.lock; do
    [[ -e $file ]] || continue
    stamp=$(stat -c %Y "$file") || continue
    (( stamp > floor )) && floor=$stamp
  done
  now=$(date +%s)
  (( now < floor )) || return 0
  status "Clock $(date -u -d "@$now" +%FT%TZ) is behind the checkout; advancing to $(date -u -d "@$((floor + 1))" +%FT%TZ)"
  sudo -n date -u -s "@$((floor + 1))" > /dev/null || status 'Could not advance the clock'
}
clock_floor

unpack() {  # bundle destination
  local name=$1 destination=$2
  mkdir -p "$destination" || return 1
  { cat device-inputs/"$name".tar.zst* | "$zstd" -dc -T0 | tar -x -C "$destination"; } 2>> "$log"
}
bundle_id() { grep " $1\.tar\.zst\." device-inputs/MANIFEST | sha256sum | cut -d' ' -f1; }
assets_id=$(bundle_id assets)
assets_stamp=rust/bin/.assets
if [[ -L rust/bin || ! -f $assets_stamp || $(<"$assets_stamp") != "$assets_id" ]] || ! models_there; then
  status 'Preparing runtime files'
  if [[ -L rust/bin ]]; then
    rm rust/bin || fail 'Could not replace the packaged runtime link'
  fi
  # The bundle brings older programs too: cut off before the install below they must not count as built.
  # Nor may a bundle half unpacked count as unpacked.
  rm -f "$stamp" "$assets_stamp" || fail 'Could not invalidate build stamp'
  unpack assets . || fail 'Could not unpack runtime files'
  # The runtime bundle (unchanged since 11-09) still carries the 10-22 panda
  # firmware and overwrites the newer one tracked in Git. The old firmware
  # blocks the blinker-Kick (0x7B1, 0x165, 0x16A) and BVM (0x400) frames.
  git checkout -q -- panda/board/obj || true
  echo "$assets_id" > "$assets_stamp"
  settle_files
  git update-index -q --refresh || true
  install_update_helper
  start_ui
fi
install_codec || fail 'Could not install the 20.8 video codec'
# The runtime bundle (unchanged since 11-09) still carries the 10-22 panda
# firmware (DEV-d48f6455ef1d-DEBUG) and overwrites the newer one tracked in Git,
# which blocks blinker-Kick (0x7B1, 0x165, 0x16A) and BVM (0x400) frames.
# Restore outside the assets-stamp check so devices already unpacked by earlier
# builds recover on update too; untracked bootstub files stay intact.
if ! git diff --quiet -- panda/board/obj; then
  git checkout -q -- panda/board/obj || true
fi
# Downloaded eGPU weights share the installed camera kernels and firmware.
cp -R device-inputs/usbgpu-models/. rust/bin/usbgpu-assets/models/ \
  || fail 'Could not install eGPU model descriptors'
# Selectable internal models ship as their own bundles so adding one does not
# change the large runtime bundle. Optional: CD210 runs if one is missing.
for internal in cheddar popv2 nd dtr6; do
  grep -q " $internal\.tar\.zst\." device-inputs/MANIFEST || continue
  internal_id=$(bundle_id "$internal")
  internal_stamp=rust/bin/.$internal
  [[ -s rust/bin/driving-models-$internal/current.json && -f $internal_stamp &&
     $(<"$internal_stamp") == "$internal_id" ]] && continue
  status "Preparing internal model $internal"
  # With its stamp: else the version before this one takes it for installed if the unpacking fails.
  rm -rf "rust/bin/driving-models-$internal" "$internal_stamp"
  if unpack "$internal" .; then
    echo "$internal_id" > "$internal_stamp"
  else
    rm -rf "rust/bin/driving-models-$internal"
    status "Internal model $internal unavailable; CD210 stays the internal model"
  fi
done
# The CD210 and driver monitoring bundles in `assets` were made before their work
# group sizes were measured. Same kernels, same answers, less GPU time. Outside the
# assets-stamp check so a change to the tables reaches devices already unpacked.
python3 -I rust/tools/model_export/work_groups.py rust/bin/driving-models rust/bin/driver-models >> "$log" 2>&1 ||
  status 'Could not tune the GPU models; they run with their shipped work group sizes'
# The carrot recognizer (lane colour/type, stop line, obstacles) for the
# Jetlink App: xiaoge sends it there with OnnxComputeMode 3. Optional.
if grep -q " recog\.tar\.zst\." device-inputs/MANIFEST; then
  recog_id=$(bundle_id recog)
  recog_stamp=rust/bin/.recog
  if [[ ! -f $recog_stamp || $(<"$recog_stamp") != "$recog_id" ]]; then
    status 'Preparing recognizer model'
    rm -rf openpilot/selfdrive/carrot/xiaoge/assets/recog "$recog_stamp"
    if unpack recog .; then
      echo "$recog_id" > "$recog_stamp"
    else
      rm -rf openpilot/selfdrive/carrot/xiaoge/assets/recog
      status 'Recognizer model unavailable; lane detection stays on the comma'
    fi
  fi
fi

# card and radarcan read DBCs from the installed companion, which no update
# refreshed: a DBC change in the checkout never reached them (Tucson 12-08,
# card looped on NEW_MSG_4B7). Copy the checkout's DBC files over it.
if [[ -d rust/bin/radarcan-dbc ]]; then
  for dbc in opendbc_repo/opendbc/dbc/*.dbc; do
    name=${dbc##*/}
    cp "$dbc" "rust/bin/radarcan-dbc/.$name.tmp" &&
      mv "rust/bin/radarcan-dbc/.$name.tmp" "rust/bin/radarcan-dbc/$name" ||
      fail "Could not install $name"
  done
fi

if [[ $(cat rust/.prebuilt-rejected 2>/dev/null) == "$head" ]]; then
  status 'The compiled files of this version did not start before, compiling on this comma instead'
elif ! $ci && [[ ( $prebuilt == 1 || $prebuilt == local ) && -f /AGNOS ]]; then
  # Wi-Fi often comes up after this starts, and compiling takes far longer than waiting.
  for delay in 5 10 15 30 30 0; do
    status 'Asking for the compiled files of this version'
    python3 -I rust/tools/device_prebuilt.py install "$head" >> "$log" 2>&1
    result=$?
    [[ $result == 11 && $delay != 0 ]] || break
    status "Waiting for the internet (Wi-Fi): $(sed -n 's/^Prebuilt unavailable: //p' "$log" | tail -n 1)"
    sleep "$delay"
  done
  case $result in
    0)
      status "Build complete in $(($(uptime_s) - started))s: prebuilt for ${head:0:9}"
      exit 0
      ;;
    10 | 11) status 'None available, compiling on this comma instead' ;;
    12)
      # A first compile here needs several times this space. After an earlier one
      # only what changed is compiled, which may still fit.
      short=$(sed -n 's/^Prebuilt unavailable: //p' "$log" | tail -n 1)
      [[ -d $store/target ]] ||
        fail "This comma has $short. Delete recordings in /data/media/0/realdata (port 6999 or SSH), then restart."
      status "$short: compiling what changed on this comma instead"
      ;;
    *) fail 'Prebuilt activation interrupted. Restart to recover.' ;;
  esac
fi

# The path stays the same across SDK updates so cargo reuses what did not change.
sdk=$store/sdk
sdk_id=$(bundle_id sdk)
if [[ ! -f $sdk/.id || $(<"$sdk/.id") != "$sdk_id" ]]; then
  status 'Preparing build tools'
  rm -rf "$sdk"
  unpack sdk "$sdk" || fail 'Could not unpack build tools'
  echo "$sdk_id" > "$sdk/.id"
fi
export PATH="$sdk/rust/bin:$sdk/capnp/usr/bin:$PATH"
export CARGO_HOME=$store/cargo-home CARGO_TARGET_DIR=$store/target CARGO_INCREMENTAL=0
export CARGO_PROFILE_RELEASE_LTO=false CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16 CARGO_PROFILE_RELEASE_DEBUG=0
export OPENPILOT_BUILD_STORE=$store
export CXX=$root/rust/tools/device_cxx.sh AR=/usr/bin/ar RANLIB=/usr/bin/ranlib
if $ci; then
  export CC=/usr/bin/gcc LIBCLANG_PATH=/usr/lib/llvm-18/lib
else
  # AGNOS 20.8 has clang 20, a linker and the C and C++ headers. libclang and cmake come with this checkout.
  tools=$store/tools
  tools_id=$(sha256sum device-inputs/arm64/tools.tar.zst | cut -d' ' -f1)
  if [[ ! -f $tools/.id || $(<"$tools/.id") != "$tools_id" ]]; then
    rm -rf "$tools"
    unpack arm64/tools "$tools" || fail 'Could not unpack the compiler helpers'
    echo "$tools_id" > "$tools/.id"
  fi
  export CC=/usr/bin/clang-20 OPENPILOT_DEVICE_CXX=/usr/bin/clang++-20 LIBCLANG_PATH=$tools/lib/aarch64-linux-gnu
  export BINDGEN_EXTRA_CLANG_ARGS='-resource-dir=/usr/lib/llvm-20/lib/clang/20'
  export PATH="$tools/bin:$PATH" LD_LIBRARY_PATH="$tools/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH"
fi
# Isolated CPUs (isolcpus) take no compile unless one is pinned there.
pinned=
if [[ -f /AGNOS ]]; then
  pinned=$(python3 -I -c '
cores = []
try:
  text = open("/sys/devices/system/cpu/isolated").read().strip()
  isolated = {c for part in text.split(",") if part
              for c in range(int(part.split("-")[0]), int(part.split("-")[-1]) + 1)}
  for core in (6, 7):
    if core in isolated and open(f"/sys/devices/system/cpu/cpu{core}/online").read().strip() == "1":
      cores.append(str(core))
except (OSError, ValueError):
  pass
print(" ".join(cores))
')
fi
if [[ -n $pinned ]]; then
  export DEVICE_BUILD_PINNED_CORES=$pinned RUSTC_WRAPPER=$root/rust/tools/device_rustc.sh
  status "Using isolated CPUs $pinned for compiles"
fi
# Collect more often; generated code does not change.
if $ci; then export CXXFLAGS='--param ggc-min-expand=20 --param ggc-min-heapsize=32768'; fi
export HOST_CC=$CC HOST_CXX=$CXX HOST_AR=$AR HOST_RANLIB=$RANLIB
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=$CC OPENPILOT_CAPNP=$sdk/capnp/usr/bin/capnp
export FFMPEG_DIR=$sdk/ffmpeg STARTUP_UI_RAYLIB_ROOT=$sdk/raylib OPENPILOT_ORT_ROOT=$sdk/ort
export ENCODER_LIBYUV_LIB=$sdk/libyuv/lib LOCATIOND_EIGEN_INCLUDE=$sdk/eigen PARAMSD_EIGEN_INCLUDE=$sdk/eigen
export OPENPILOT_OPENCV_ROOT=$sdk/opencv OPENPILOT_WEBCAM_OPENCV_ROOT=$sdk/opencv
link_dirs=("$sdk/capnp/usr/lib/aarch64-linux-gnu" "$sdk/ffmpeg/lib" "$sdk/opencv/install/lib")
$ci || link_dirs+=("$root/rust/bin/lib")
LD_LIBRARY_PATH="$(IFS=:; echo "${link_dirs[*]}"):$LD_LIBRARY_PATH"
RUSTFLAGS=
for directory in "${link_dirs[@]}"; do
  RUSTFLAGS+=" -C link-arg=-Wl,-rpath-link,$directory"
done
export RUSTFLAGS

# A power cut while a compile writes its library leaves a zero-length file that
# cargo still trusts, and every later build fails on it ("memory map must have
# a non-zero length", libopenpilot_cluster, 2026-11-29); a zero-length binary
# (journald-rs) was installed as is and the manager exited on it. Drop every
# such library or binary with its fingerprint so only those units rebuild.
# target/release holds the build scripts and proc macros, the first things a build makes.
for release in "$store"/target/release "$store"/target/aarch64-unknown-linux-gnu/release; do
  deps=$release/deps
  [[ -d $deps && -d $release/build ]] || continue
  while IFS= read -r -d '' broken; do
    unit=$broken; [[ $unit != "$release"/build/* ]] || unit=$(dirname "$unit")
    unit=$(basename "$unit"); unit=${unit#lib}; unit=${unit%.*}
    hash=${unit##*-}
    [[ -n $hash && $hash != "$unit" ]] || continue
    rm -f "$broken" "$deps"/*-"$hash".* "$deps"/*-"$hash"
    rm -rf "$release"/.fingerprint/*-"$hash"
    status "Removed a broken build output: ${unit%-*}"
  done < <(find "$deps" "$release/build" -maxdepth 2 -type f -size 0 ! -name '*.d' \
             \( -path "$deps/*" -o -name 'build[-_]script*' \) -print0)
done

mapfile -t arguments < <(python3 -I -c '
import json
args = json.load(open("rust/ci/runtime/build-args.json"))
for i, value in enumerate(args):
  if value in ("--bin", "-p"):
    if args[i + 1] not in ("openpilot-runtime-install", "openpilot-runtime-installer"):
      print(value); print(args[i + 1])
  elif value == "--features":
    print(value); print(args[i + 1])
')
binaries=()
for ((i = 0; i < ${#arguments[@]}; i++)); do
  [[ ${arguments[i]} == --bin ]] && binaries+=("${arguments[i + 1]}")
done
# Only a local build owns a Cargo cache. Build the helper beside its outputs
# without installing it in rust/bin or adding it to the prebuilt archive.
if ! $ci; then
  arguments+=(--bin openpilot-sweep-target)
fi

compile() {
  local jobs=$1 done=0 line
  status "Compiling with $jobs jobs"
  # The compiler, not the display or recovery server, is what the kernel should
  # stop when memory runs out; a smaller job count then continues its results.
  # Progress and diagnostics stay on stderr; the JSON list of every unit this
  # build used goes to a file, so device_cleanup.sh can drop all other outputs.
  while IFS= read -r line; do
    echo "$line" >> "$log"
    case $line in
      *Compiling*)
        done=$((done + 1))
        [[ -n $ui ]] && echo "Compiling ${line##*Compiling } · $done" >> "$status_file"
        ;;
    esac
  done < <(
    runner=()
    if ! $ci; then
      echo 1000 > /proc/self/oom_score_adj
      runner=(taskset -c 0-7)
    fi
    exec "${runner[@]}" cargo --config 'source.crates-io.replace-with="device-vendor"' \
      --config "source.device-vendor.directory=\"$sdk/vendor\"" \
      build --manifest-path rust/Cargo.toml --locked --offline --release \
      --message-format=json-render-diagnostics \
      --target aarch64-unknown-linux-gnu -j "$jobs" "${arguments[@]}" 2>&1 > "$store/artifacts.jsonl"
    )
  wait $!
  local result=$?
  compiled=$((compiled + done))
  return $result
}

built=
compiled=0
attempts=(6 4 3 2)
if $ci; then attempts=(4); fi
for jobs in "${attempts[@]}"; do
  if compile "$jobs"; then
    built=1
    break
  fi
  status "Compile stopped with $jobs jobs"
done
[[ -n $built ]] || fail 'Compilation failed'

output=$store/target/aarch64-unknown-linux-gnu/release
rustc --crate-type=cdylib --edition=2021 -C opt-level=3 -C panic=abort -C strip=debuginfo --target aarch64-unknown-linux-gnu \
  -C linker="$CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER" rust/crates/usbgpu/src/frame_bridge.rs \
  -o "$output/libcarrot_egpu.so" >> "$log" 2>&1 || fail 'Could not compile the eGPU frame bridge'
binaries+=(libcarrot_egpu.so)

if $ci; then
  status 'Compiled prebuilt binaries'
  exit 0
fi

status 'Installing'
[[ $(git rev-parse HEAD) == "$head" ]] || fail 'Checkout changed while building'
rm -f "$stamp" || fail 'Could not invalidate build stamp'
for binary in "${binaries[@]}"; do
  cp "$output/$binary" "rust/bin/.$binary.tmp" && mv "rust/bin/.$binary.tmp" "rust/bin/$binary" ||
    fail "Could not install $binary"
done
install -m 755 rust/tools/device_stage_update.sh rust/bin/openpilot-runtime-install ||
  fail 'Could not install the update helper'
# A previous packaged runtime is no longer referenced by anything after this point.
rm -rf rust/.runtime-packages rust/.runtime-active rust/.runtime-bootstrap \
  rust/.runtime-install-rollback rust/.runtime-install-journal.json rust/runtime-manifest.json
rm -f rust/bin/.prebuilt-os
echo "$head" > "$stamp.tmp" && mv "$stamp.tmp" "$stamp" || fail 'Could not commit build stamp'
# One line the startup report carries (carrot_man appends this log's status
# lines): an update that kept its build cache compiles only what changed.
status "Build complete in $(($(uptime_s) - started))s: $compiled crates compiled for ${head:0:9}"
# Only this version stays: older build outputs, checkouts and history go.
bash rust/tools/device_cleanup.sh now "$root" "$store" || status 'Update cleanup failed'
