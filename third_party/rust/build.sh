#!/usr/bin/env bash
# Build one Cargo workspace on the device. Only the first build needs a network,
# to fetch Rust; the crates must be in the workspace.
#
#   build.sh <workspace> <file>...
#
# Builds the workspace in release mode, then puts the named files from
# target/release in <CARROT_RUST_DIR>/out/<workspace name>. An unfinished or
# failed build leaves the previous files alone, and the next call continues
# where this one stopped.
#
# CARROT_RUST_DIR         where Rust and build results live (/data/carrot_rust)
# CARROT_RUST_JOBS        compilers at once (every core)
# CARROT_RUST_TIME_LIMIT  seconds the whole build may take (no limit)
# CARROT_RUST_FETCH_LIMIT seconds to fetch Rust; the next call continues (no limit)
#
# Exit: 0 built, 1 failed, 2 cannot build here, 3 Rust is not fetched yet,
# 124 out of time.
# Compiler output goes only to <CARROT_RUST_DIR>/<workspace name>.log, so a
# stalled display that reads our output cannot block the compiler.
set -uo pipefail

here=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
store=${CARROT_RUST_DIR:-/data/carrot_rust}
limit=${CARROT_RUST_TIME_LIMIT:-0}

stop() { echo "$2" >&2; exit "$1"; }

(( $# >= 2 )) || stop 2 'usage: build.sh <workspace> <file>...'
workspace=$(CDPATH='' cd -- "$1" && pwd -P) || exit 2
shift
name=${workspace##*/}
out=$store/out/$name
wanted=$(sed -n 's/^channel *= *"\(.*\)"/\1/p' "$workspace/rust-toolchain.toml" 2>/dev/null)
[[ $wanted == "$(<"$here/VERSION")" ]] ||
  stop 2 "$name wants Rust ${wanted:-(no rust-toolchain.toml)}, the version here is $(<"$here/VERSION")"

mkdir -p "$store/build" "$store/out" || exit 2
exec 9> "$store/lock"
flock -n 9 || stop 2 'another Rust build is running'

# The same compiler the openpilot build uses; Rust needs it for linking.
for cc in clang clang-20 gcc ''; do command -v "$cc" > /dev/null && break; done
[[ -n $cc ]] || stop 2 'no C compiler to link with'
cxx=${cc/clang/clang++}
cxx=${cxx/gcc/g++}

echo 'Preparing Rust'
rust=$(python3 "$here/toolchain.py" "$store" --seconds "${CARROT_RUST_FETCH_LIMIT:-inf}")
case $? in 0) ;; 3) exit 3 ;; *) exit 2 ;; esac
target=$store/build/$name
log=$store/$name.log
: > "$log"
export PATH="$rust/bin:$PATH" CARGO_HOME="$store/cargo-home" CARGO_TARGET_DIR="$target"
export CARGO_INCREMENTAL=0 CC="$cc" CXX="$cxx"
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER="$cc"

# A power cut can leave zero-length outputs that Cargo still trusts. Drop them
# with their fingerprint so that only those units are built again.
drop_empty_outputs() {
  local file unit hash
  while IFS= read -r -d '' file; do
    unit=${file##*/}
    unit=${unit%%.*}
    hash=${unit##*-}
    [[ $hash =~ ^[0-9a-f]{16}$ ]] || continue
    rm -rf "$target"/release/deps/*"-$hash" "$target"/release/deps/*"-$hash".* \
      "$target"/release/.fingerprint/*"-$hash"
  done < <(find "$target/release/deps" -maxdepth 1 -type f -size 0 ! -name '*.d' -print0 2>/dev/null)
}

compile() {  # jobs
  local left=0
  if (( limit )); then
    left=$((limit - SECONDS))
    (( left > 0 )) || return 124
  fi
  echo "Building $name with $1 jobs"
  (
    exec 9>&-
    # If memory runs out the kernel should stop the compiler, not openpilot.
    echo 1000 2>/dev/null > /proc/self/oom_score_adj
    cd "$workspace" || exit 1
    # timeout leaves our process group; without a limit the caller can stop all of it.
    (( left )) && exec timeout -k 10 "$left" cargo build --release --locked --offline -j "$1"
    exec cargo build --release --locked --offline -j "$1"
  ) >> "$log" 2>&1
}

build() {
  local jobs result from
  jobs=${CARROT_RUST_JOBS:-$(nproc)}
  while :; do
    from=$(stat -c %s "$log")
    compile "$jobs"
    result=$?
    # Fewer jobs only help when the kernel killed a compiler.
    (( result && result != 124 && jobs > 1 )) || return "$result"
    tail -c "+$((from + 1))" "$log" | grep -q 'signal: 9' || return "$result"
    jobs=$((jobs / 2))
  done
}

resumed=0
[[ -e $target/.unfinished ]] && resumed=1
mkdir -p "$target" && touch "$target/.unfinished" || exit 2
drop_empty_outputs
build
result=$?
if (( result && result != 124 && resumed )); then
  # The leftovers of an interrupted build may be the reason: once from scratch.
  echo 'Starting over after an interrupted build'
  rm -rf "$target"
  mkdir -p "$target" && touch "$target/.unfinished" || exit 2
  build
  result=$?
fi
(( result != 124 )) || stop 124 "Out of time, continuing next time. Log: $log"
rm -f "$target/.unfinished"
(( result == 0 )) || stop 1 "Build failed. Log: $log"

rm -rf "$out.new" && mkdir "$out.new" || exit 1
for file in "$@"; do
  cp -- "$target/release/$file" "$out.new/" || stop 1 "The build made no $file"
done
sync
rm -rf "$out" && mv -T "$out.new" "$out" || exit 1
sync
echo "Built $name in ${SECONDS}s"
