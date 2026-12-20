#!/usr/bin/env bash
# Prebuilt runtime. GitHub's arm64 runner compiles a commit exactly as the
# device would (prebuilt_build.sh, same SDK, settings and /data paths) and
# publishes every binary on the release prebuilt-<commit> of
# bin9208/openpilot-rust, with a manifest of their SHA-256 sums. A device
# downloads only the binaries that differ from the ones it has, checks each
# against the manifest and installs them instead of compiling. When there is
# no prebuilt for the commit, no network, or anything does not match,
# device_build.sh compiles on the device as before.
#
#   prebuilt.sh fetch ROOT STORE COMMIT WAIT   download into STORE/prebuilt/COMMIT,
#                                              waiting up to WAIT s for the network;
#                                              1 = this commit has none, 3 = not
#                                              reachable, 4 = download interrupted
#   prebuilt.sh install ROOT STORE COMMIT      move the download into ROOT/rust/bin
#   prebuilt.sh pack ROOT OUTPUT COMMIT BUILT  (runner) manifest + <binary>.zst
#
# Progress lines go to stdout, for the spinner.
set -uo pipefail
here=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P) || exit 1
source "$here/device_env.sh" || exit 1
base=${CARROT_PREBUILT_URL:-https://github.com/bin9208/openpilot-rust/releases/download}

uptime_s() { cut -d. -f1 /proc/uptime; }
digest() { sha256sum "$1" 2>/dev/null | cut -d' ' -f1; }

# The manifest: "commit <sha>", then "<sha256> <bytes> <binary>" for exactly
# the binaries this checkout installs.
check_manifest() {
  local root=$1 manifest=$2 commit=$3 hash size name
  [[ $(head -n 1 "$manifest") == "commit $commit" ]] || return 1
  while read -r hash size name; do
    [[ $hash =~ ^[0-9a-f]{64}$ && $size =~ ^[0-9]+$ && $name =~ ^[A-Za-z0-9._-]+$ ]] || return 1
  done < <(tail -n +2 "$manifest")
  diff -q <(tail -n +2 "$manifest" | cut -d' ' -f3 | sort) <(device_binaries "$root" | sort) > /dev/null
}

lock() {
  mkdir -p "$1" || return 1
  exec {held}> "$1/.lock" || return 1
  # The update hook and the boot build may both fetch.
  flock -w 1800 "$held"
}

fetch() {
  local root=$1 store=$2 commit=$3 wait=${4:-0}
  [[ $commit =~ ^[0-9a-f]{40}$ && $wait =~ ^[0-9]+$ ]] || return 2
  local top=$store/prebuilt dir=$store/prebuilt/$commit url=$base/prebuilt-$commit
  lock "$top" || { echo 'Prebuilt runtime: download busy'; return 4; }
  [[ -f $dir/.complete ]] && return 0
  local old
  for old in "$top"/*; do
    [[ -d $old && $old != "$dir" ]] && rm -rf -- "$old"
  done
  mkdir -p "$dir" || return 1
  local deadline=$(($(uptime_s) + wait)) rc http
  while :; do
    http=$(curl -fsSL --connect-timeout 5 --max-time 30 -w '%{http_code}' -o "$dir/manifest.tmp" "$url/manifest")
    rc=$?
    (( rc == 0 )) && break
    # Only 404 says there is none; a busy or failing server is tried again.
    if (( rc == 22 )) && [[ $http == 404 ]]; then
      echo "No prebuilt runtime for ${commit:0:9}"
      rm -rf -- "$dir"
      return 1
    fi
    if (( $(uptime_s) >= deadline )); then
      echo "Prebuilt runtime not reachable (curl $rc)"
      return 3
    fi
    sleep 3
  done
  mv "$dir/manifest.tmp" "$dir/manifest" || return 1
  if ! check_manifest "$root" "$dir/manifest" "$commit"; then
    echo 'Prebuilt runtime does not match this checkout'
    rm -rf -- "$dir"
    return 1
  fi
  local hash size name need=() bytes=0
  while read -r hash size name; do
    [[ -f $dir/$name && $(digest "$dir/$name") == "$hash" ]] && continue
    [[ -f $root/rust/bin/$name && $(digest "$root/rust/bin/$name") == "$hash" ]] && continue
    need+=("$name")
    bytes=$((bytes + size))
  done < <(tail -n +2 "$dir/manifest")
  local count=0 total=${#need[@]} expected
  echo "Prebuilt runtime: $total binaries to download ($((bytes >> 20)) MB unpacked)"
  for name in "${need[@]}"; do
    count=$((count + 1))
    echo "Downloading $count/$total $name"
    expected=$(awk -v n="$name" '$3 == n {print $1}' "$dir/manifest")
    if ! curl -fsSL --retry 2 --connect-timeout 10 --max-time 900 "$url/$name.zst" |
      unzstd_stream > "$dir/.$name.tmp" ||
      [[ $(digest "$dir/.$name.tmp") != "$expected" ]]; then
      rm -f -- "$dir/.$name.tmp"
      echo "Prebuilt $name failed to download"
      return 4
    fi
    chmod 755 "$dir/.$name.tmp" && mv "$dir/.$name.tmp" "$dir/$name" || return 1
  done
  touch "$dir/.complete"
}

install() {
  local root=$1 store=$2 commit=$3
  local top=$store/prebuilt dir=$store/prebuilt/$commit hash size name
  lock "$top" || return 1
  [[ -f $dir/.complete ]] && check_manifest "$root" "$dir/manifest" "$commit" || return 1
  # Everything is checked before rust/bin changes: a downloaded copy or the
  # installed binary must carry the manifest's sum.
  while read -r hash size name; do
    if [[ -f $dir/$name ]]; then
      [[ $(digest "$dir/$name") == "$hash" ]] || { rm -f "$dir/.complete"; return 1; }
    else
      [[ $(digest "$root/rust/bin/$name") == "$hash" ]] || { rm -f "$dir/.complete"; return 1; }
    fi
  done < <(tail -n +2 "$dir/manifest")
  # Same filesystem: each binary is renamed into place. A cut in between
  # leaves no stamp, and the next start finds the moved ones already
  # installed and moves the rest.
  while read -r hash size name; do
    [[ -f $dir/$name ]] || continue
    mv -f -- "$dir/$name" "$root/rust/bin/$name" || return 1
  done < <(tail -n +2 "$dir/manifest")
  rm -rf -- "$dir"
}

pack() {
  local root=$1 output=$2 commit=$3 built=$4 name file
  mkdir -p "$output" || return 1
  echo "commit $commit" > "$output/manifest"
  while IFS= read -r name; do
    file=$built/$name
    [[ -s $file ]] || { echo "missing $file" >&2; return 1; }
    echo "$(digest "$file") $(stat -c %s "$file") $name" >> "$output/manifest"
    zstd -19 -T0 -q -f "$file" -o "$output/$name.zst" || return 1
  done < <(device_binaries "$root")
}

command=${1:-}
shift || true
case $command in
  fetch) (( $# == 4 )) && fetch "$@" ;;
  install) (( $# == 3 )) && install "$@" ;;
  pack) (( $# == 4 )) && pack "$@" ;;
  *) echo 'usage: prebuilt.sh fetch|install|pack ...' >&2; exit 2 ;;
esac
