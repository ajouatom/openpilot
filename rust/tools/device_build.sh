#!/usr/bin/env bash
# Follows carrot's system/manager/build.py: show the spinner, compile in place,
# retry with fewer jobs when memory runs out, show an error window on failure.
# Everything needed is received with the Git branch, so no network is used here.
set -uo pipefail

root=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)
cd "$root" || exit 1
head=$(git rev-parse HEAD) || exit 1
stamp=rust/.device-built
if [[ -x rust/bin/openpilot-launch && -f $stamp && $(<"$stamp") == "$head" ]]; then
  exit 0
fi

# Earlier builds hid the unpacked models with skip-worktree. Git then refused
# to switch to any branch where those files differ, such as the original
# carrot branch ("not uptodate. Cannot merge"), so the device stayed here.
hidden=$(git ls-files -v | sed -n 's/^S //p')
if [[ -n $hidden ]]; then
  printf '%s\n' "$hidden" | xargs -d '\n' git update-index --no-skip-worktree --
  git update-index -q --refresh || true
fi

store=${OPENPILOT_BUILD_STORE:-/data/openpilot-build}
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
start_ui() {
  [[ -z $ui && -x rust/bin/openpilot-spinner ]] || return 0
  local fifo=$store/spinner.fifo
  rm -f "$fifo" && mkfifo "$fifo" || return 0
  : > "$status_file"
  rust/bin/openpilot-spinner --source-root "$root" < "$fifo" >> "$log" 2>&1 &
  ui=$!
  tail -n +1 -F "$status_file" 2>/dev/null > "$fifo" &
  feeder=$!
  if [[ -x rust/bin/openpilot-carrot-recovery ]]; then
    rust/bin/openpilot-carrot-recovery --port 6999 >> "$log" 2>&1 &
    recovery=$!
  fi
}
status() {
  echo "[$(($(uptime_s) - started))s] $1" >> "$log"
  [[ -n $ui ]] && echo "$1" >> "$status_file"
}
fail() {
  status "$1"
  [[ -n $feeder ]] && kill "$feeder" 2>/dev/null
  [[ -n $ui ]] && kill "$ui" 2>/dev/null
  ui=
  feeder=
  if [[ -x rust/bin/openpilot-text-window ]]; then
    rust/bin/openpilot-text-window --source-root "$root" \
      --text "openpilot failed to build

$1

Log: $log
Recovery: port 6999

$(tail -n 40 "$log")"
  fi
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
  install -m 755 rust/tools/device_stage_update.sh rust/bin/openpilot-runtime-install
}
install_update_helper
start_ui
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

# The compile settings and unzstd_stream, shared with the prebuilt build.
source rust/tools/device_env.sh || fail 'Could not read the build settings'

unpack() {  # bundle destination
  local name=$1 destination=$2
  mkdir -p "$destination" || return 1
  cat device-inputs/"$name".tar.zst.* | unzstd_stream | tar -x -C "$destination"
}
bundle_id() { grep " $1\.tar\.zst\." device-inputs/MANIFEST | sha256sum | cut -d' ' -f1; }
# The path stays the same across SDK updates so cargo reuses what did not change.
sdk=$store/sdk
sdk_id=$(bundle_id sdk)
if [[ ! -f $sdk/.id || $(<"$sdk/.id") != "$sdk_id" ]]; then
  status 'Preparing build tools'
  rm -rf "$sdk"
  unpack sdk "$sdk" || fail 'Could not unpack build tools'
  echo "$sdk_id" > "$sdk/.id"
fi
# Git holds these as LFS pointers. Carrot Web's updater resets the checkout, and
# AGNOS 20.8 has no git-lfs, so the unpacked files turn into their pointers
# again. A copy is kept here; without a matching one the bundle is unpacked.
lfs_files=(openpilot/selfdrive/carrot/web/assets/alert_camera.svg
  openpilot/selfdrive/carrot/web/assets/alert_police.svg
  openpilot/selfdrive/carrot/xiaoge/assets/lane.onnx
  openpilot/selfdrive/carrot/xiaoge/assets/v_asm_model.onnx)
is_pointer() { [[ -f $1 && $(stat -c %s "$1") -lt 1024 ]] && grep -aq '^version https://git-lfs' "$1"; }
restore_lfs() {  # 1 when a file is still a pointer
  local file copy oid missing=0
  for file in "${lfs_files[@]}"; do
    copy=$store/lfs-files/${file##*/}
    if is_pointer "$file"; then
      oid=$(sed -n 's/^oid sha256://p' "$file")
      if [[ -f $copy && $(sha256sum "$copy" | cut -d' ' -f1) == "$oid" ]]; then
        cp "$copy" "$file.tmp" && mv "$file.tmp" "$file" || missing=1
      else
        missing=1
      fi
    elif [[ -f $file ]] && ! cmp -s "$file" "$copy"; then
      mkdir -p "$store/lfs-files" && cp "$file" "$copy.tmp" && mv "$copy.tmp" "$copy"
    fi
  done
  return $missing
}
assets_id=$(bundle_id assets)
assets_stamp=rust/bin/.assets
if [[ -L rust/bin || ! -f $assets_stamp || $(<"$assets_stamp") != "$assets_id" ]] || ! restore_lfs; then
  status 'Preparing runtime files'
  if [[ -L rust/bin ]]; then
    rm rust/bin || fail 'Could not replace the packaged runtime link'
  fi
  unpack assets . || fail 'Could not unpack runtime files'
  echo "$assets_id" > "$assets_stamp"
  # The unpacked models equal their LFS pointers through the clean filter;
  # refreshing the index is enough for Git to see the checkout as unchanged.
  git update-index -q --refresh || true
  restore_lfs || true
  install_update_helper
  start_ui
fi
# The runtime bundle (unchanged since 11-09) still carries the 10-22 panda
# firmware (DEV-d48f6455ef1d-DEBUG) and overwrites the newer one tracked in Git,
# which blocks blinker-Kick (0x7B1, 0x165, 0x16A) and BVM (0x400) frames.
# Restore outside the assets-stamp check so devices already unpacked by earlier
# builds recover on update too; untracked bootstub files stay intact.
if ! git diff --quiet -- panda/board/obj; then
  git checkout -q -- panda/board/obj || true
fi
# AGNOS 20.8 dropped libx264, which the bundled libavcodec needs: without it
# the manager, loggerd, encoderd and webrtc do not start. These are Ubuntu
# noble's own builds (see rust/runtime-libs/README.md), so 19.8 is unchanged.
for library in rust/runtime-libs/*.so.*; do
  [[ -f $library ]] || continue
  if ! cmp -s "$library" "rust/bin/lib/${library##*/}"; then
    install -D -m 644 "$library" "rust/bin/lib/${library##*/}" \
      || fail "Could not install ${library##*/}"
  fi
done
# Downloaded eGPU weights share the installed camera kernels and firmware.
cp -R device-inputs/usbgpu-models/. rust/bin/usbgpu-assets/models/ \
  || fail 'Could not install eGPU model descriptors'
# Selectable internal models ship as their own bundles so adding one does not
# change the large runtime bundle. Optional: CD210 runs if one is missing.
for internal in cheddar popv2 nd dtr6 scarab k-model; do
  grep -q " $internal\.tar\.zst\." device-inputs/MANIFEST || continue
  internal_id=$(bundle_id "$internal")
  internal_stamp=rust/bin/.$internal
  [[ -f $internal_stamp && $(<"$internal_stamp") == "$internal_id" ]] && continue
  status "Preparing internal model $internal"
  rm -rf "rust/bin/driving-models-$internal"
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
    rm -rf openpilot/selfdrive/carrot/xiaoge/assets/recog
    if unpack recog .; then
      echo "$recog_id" > "$recog_stamp"
    else
      rm -rf openpilot/selfdrive/carrot/xiaoge/assets/recog
      status 'Recognizer model unavailable; lane detection stays on the comma'
    fi
  fi
fi
# The NOO traffic light recognizer (NooLightVision) for the Jetlink App: xiaoge
# sends the road and wide camera tops there. Optional: without it drivingd keeps
# the NOO model's light.
if grep -q " tlight\.tar\.zst\." device-inputs/MANIFEST; then
  tlight_id=$(bundle_id tlight)
  tlight_stamp=rust/bin/.tlight
  if [[ ! -f $tlight_stamp || $(<"$tlight_stamp") != "$tlight_id" ]]; then
    status 'Preparing traffic light model'
    rm -rf openpilot/selfdrive/carrot/xiaoge/assets/tlight
    if unpack tlight .; then
      echo "$tlight_id" > "$tlight_stamp"
    else
      rm -rf openpilot/selfdrive/carrot/xiaoge/assets/tlight
      status 'Traffic light model unavailable; NOO keeps the model light'
    fi
  fi
fi

device_env "$root" "$sdk" "$store"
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

# A power cut while a compile writes its library leaves a zero-length file that
# cargo still trusts, and every later build fails on it ("memory map must have
# a non-zero length", libopenpilot_cluster, 2026-11-29); a zero-length binary
# (journald-rs) was installed as is and the manager exited on it. Drop every
# such library or binary with its fingerprint so only those units rebuild.
deps=$store/target/aarch64-unknown-linux-gnu/release/deps
if [[ -d $deps ]]; then
  while IFS= read -r -d '' broken; do
    unit=$(basename "$broken"); unit=${unit#lib}; unit=${unit%.*}
    hash=${unit##*-}
    [[ -n $hash && $hash != "$unit" ]] || continue
    rm -f "$deps"/*-"$hash".* "$deps"/*-"$hash"
    rm -rf "$store"/target/aarch64-unknown-linux-gnu/release/.fingerprint/*-"$hash"
    status "Removed a broken build output: ${unit%-*}"
  done < <(find "$deps" -maxdepth 1 -type f -size 0 ! -name '*.d' -print0)
fi

mapfile -t arguments < <(device_arguments "$root")
binaries=()
for ((i = 0; i < ${#arguments[@]}; i++)); do
  [[ ${arguments[i]} == --bin ]] && binaries+=("${arguments[i + 1]}")
done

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
    echo 1000 > /proc/self/oom_score_adj
    exec taskset -c 0-7 "${device_cargo[@]}" -j "$jobs" "${arguments[@]}" 2>&1 > "$store/artifacts.jsonl"
    )
  wait $!
  local result=$?
  compiled=$((compiled + done))
  return $result
}

# The prebuilt runtime (prebuilt.sh): binaries GitHub's arm64 runner compiled
# for this exact commit with the settings above, fetched by the Git hook right
# after the update or here. Anything missing or wrong compiles on the device.
prebuilt_hook() {
  local hooks name file
  hooks=$(git rev-parse --git-path hooks) || return 0
  mkdir -p "$hooks" || return 0
  for name in post-merge post-checkout; do
    file=$hooks/$name
    # A hook someone else wrote stays.
    [[ ! -e $file ]] || grep -q carrot-prebuilt-prefetch "$file" || continue
    cat > "$file.tmp" <<'HOOK' && chmod 755 "$file.tmp" && mv "$file.tmp" "$file"
#!/bin/sh
# carrot-prebuilt-prefetch, written by rust/tools/device_build.sh: after a pull
# or branch change, download the new commit's prebuilt runtime while the
# network is there, so the next start installs it instead of compiling.
[ "${0##*/}" = post-checkout ] && [ "${3:-1}" != 1 ] && exit 0
root=$(git rev-parse --show-toplevel 2>/dev/null) || exit 0
commit=$(git rev-parse HEAD 2>/dev/null) || exit 0
store=${OPENPILOT_BUILD_STORE:-/data/openpilot-build}
[ -f "$root/rust/tools/prebuilt.sh" ] && [ -d "$store" ] || exit 0
setsid nohup nice -n 10 bash "$root/rust/tools/prebuilt.sh" fetch "$root" "$store" "$commit" 120 \
  < /dev/null >> "$store/prebuilt.log" 2>&1 &
exit 0
HOOK
  done
}
# AGNOS 20.8 ships neither GCC nor CMake, so there the prebuilt runtime is the
# only one that can be installed.
can_compile=0
[[ -x /usr/bin/gcc ]] && can_compile=1

# A Python carrot branch builds with SCons, which writes these tracked files
# again, and Git carries them along when the branch is changed. They counted as
# local source changes: the prebuilt was refused, and a C3X on 20.8 stopped at
# "Compilation failed" (EV6, 2026-12-20). No binary is built from them, but the
# car's DBC is read from here, so this commit's own files have to be back. What
# they replace is kept in STORE/restored-files.diff.
restore_build_output() {
  local files=(':(glob)opendbc_repo/opendbc/dbc/*_generated.dbc'
    ':(glob)openpilot/selfdrive/assets/fonts/*.fnt'
    ':(glob)openpilot/selfdrive/assets/fonts/*.png')
  git diff --quiet HEAD -- "${files[@]}" 2>> "$log" && return 0
  status 'Restoring generated DBC and font files'
  git diff --binary HEAD -- "${files[@]}" > "$store/restored-files.diff" 2>> "$log"
  git checkout -q HEAD -- "${files[@]}" 2>> "$log" || status 'Could not restore the generated files'
}

prebuilt_try() {
  [[ ${CARROT_PREBUILT:-1} != 0 ]] || return 1
  local changes code installs=0
  # Binaries of the commit, not of local edits. The models and the two icons
  # are LFS files: unpacked, they differ from Git where its LFS filter is not
  # set up.
  changes=$(git diff --name-only HEAD -- . ':(exclude)*.onnx' \
    ':(exclude)openpilot/selfdrive/carrot/web/assets/alert_camera.svg' \
    ':(exclude)openpilot/selfdrive/carrot/web/assets/alert_police.svg' 2>> "$log") ||
    changes='unknown (git diff failed)'
  if [[ -n $changes ]]; then
    echo "[$(($(uptime_s) - started))s] Changed files: $(head -n 10 <<< "$changes" | paste -sd ' ')" >> "$log"
    if (( can_compile )); then
      status 'Local source changes: compiling instead of the prebuilt runtime'
      return 1
    fi
    status 'This OS cannot compile local source changes: using the prebuilt runtime'
  fi
  status 'Looking for a prebuilt runtime'
  while :; do
    bash rust/tools/prebuilt.sh fetch "$root" "$store" "$head" "${CARROT_PREBUILT_WAIT:-30}" 2>> "$log" |
      while IFS= read -r line; do status "$line"; done
    code=${PIPESTATUS[0]}
    case $code in
      0)
        status 'Installing the prebuilt runtime'
        bash rust/tools/prebuilt.sh install "$root" "$store" "$head" >> "$log" 2>&1 && return 0
        if (( can_compile || ++installs == 3 )); then
          status 'Prebuilt runtime did not match; compiling instead'
          return 1
        fi
        ;;
      3 | 4)
        (( can_compile )) && return 1
        # Compiling cannot work here, so wait: a phone's hotspot or the home
        # Wi-Fi may come up minutes after the start. Port 6999 stays open.
        if (( code == 3 )); then
          status 'Waiting for the internet to download this version'
        else
          status 'Download interrupted; trying again'
        fi
        ;;
      *) return 1 ;;
    esac
    sleep 5
  done
}

compiled=0
restore_build_output
if prebuilt_try; then
  result="prebuilt runtime installed for ${head:0:9}"
else
  built=
  for jobs in 6 4 3 2; do
    if compile "$jobs"; then
      built=1
      break
    fi
    status "Compile stopped with $jobs jobs"
    # Fewer jobs help against a full memory, not against a missing compiler.
    (( can_compile )) || break
  done
  if [[ -z $built ]]; then
    (( can_compile )) || fail 'No prebuilt runtime for this version, and this OS cannot compile it.
Restart later with internet, or choose another version on port 6999.'
    fail 'Compilation failed'
  fi

  status 'Installing'
  output=$store/target/aarch64-unknown-linux-gnu/release
  for binary in "${binaries[@]}"; do
    cp "$output/$binary" "rust/bin/.$binary.tmp" && mv "rust/bin/.$binary.tmp" "rust/bin/$binary" ||
      fail "Could not install $binary"
  done
  result="$compiled crates compiled for ${head:0:9}"
fi
install -m 755 rust/tools/device_stage_update.sh rust/bin/openpilot-runtime-install ||
  fail 'Could not install the update helper'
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

# A previous packaged runtime is no longer referenced by anything after this point.
rm -rf rust/.runtime-packages rust/.runtime-active rust/.runtime-bootstrap \
  rust/.runtime-install-rollback rust/.runtime-install-journal.json rust/runtime-manifest.json
echo "$head" > "$stamp"
# One line the startup report carries (carrot_man appends this log's status
# lines): an update that kept its build cache compiles only what changed.
status "Build complete in $(($(uptime_s) - started))s: $result"
prebuilt_hook
# Only this version stays: older build outputs, checkouts and history go.
bash rust/tools/device_cleanup.sh now "$root" "$store" || status 'Update cleanup failed'
