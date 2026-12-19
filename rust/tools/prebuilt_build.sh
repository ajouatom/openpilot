#!/usr/bin/env bash
# GitHub's arm64 runner (.github/workflows/prebuilt.yml): compile the checkout
# at ROOT, which sits at /data/openpilot as on a comma, with the device's SDK
# and settings (device_env.sh), then pack its binaries for prebuilt.sh.
#
#   prebuilt_build.sh ROOT STORE OUTPUT
set -euo pipefail
root=$1 store=$2 output=$3
cd "$root"
source rust/tools/device_env.sh
commit=$(git rev-parse HEAD)
sdk=$store/sdk
sdk_id=$(grep ' sdk\.tar\.zst\.' device-inputs/MANIFEST | sha256sum | cut -d' ' -f1)
if [[ ! -f $sdk/.id || $(<"$sdk/.id") != "$sdk_id" ]]; then
  rm -rf "$sdk"
  mkdir -p "$sdk"
  cat device-inputs/sdk.tar.zst.* | zstd -dc -T0 | tar -x -C "$sdk"
  echo "$sdk_id" > "$sdk/.id"
fi
device_env "$root" "$sdk" "$store"
# A fresh checkout makes every file newer than the cached outputs, so cargo
# would rebuild every path crate. Set unchanged files back (prebuilt_mtime.py).
# The index is written only after a whole successful build below; a cache saved
# from a failed build has none and rebuilds as before.
index=$store/target/.prebuilt-source-index
if [[ -f $index ]]; then
  python3 -I rust/tools/prebuilt_mtime.py "$root" "$index"
fi
rm -f "$index"
mapfile -t arguments < <(device_arguments "$root")
started=$SECONDS
"${device_cargo[@]}" -j "${PREBUILT_JOBS:-$(nproc)}" "${arguments[@]}" > "$store/artifacts.jsonl"
echo "compiled in $((SECONDS - started)) s"
bash rust/tools/prebuilt.sh pack "$root" "$output" "$commit" "$store/target/aarch64-unknown-linux-gnu/release"
echo "packed $(($(du -sb "$output" | cut -f1) >> 20)) MB for $(($(wc -l < "$output/manifest") - 1)) binaries"
# Keep only this build's outputs in the cache, as the device does.
python3 -I rust/tools/device_sweep_target.py "$store/target" "$store/artifacts.jsonl"
git ls-files -s -z > "$index"
