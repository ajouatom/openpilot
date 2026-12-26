#!/usr/bin/env bash
# Exercise both trial entries on port 7000 without exposing a host listener.
set -euo pipefail
[[ $(uname -s) == Linux && $(uname -m) =~ ^(x86_64|aarch64)$ && ! -e /TICI && ! -e /AGNOS ]]
if [[ $# == 4 && ( $1 == --upgrade || $1 == --upgrade-preview ) ]]; then
  # PC rehearsal using two previously verified Actions archives.
  [[ -x "$2" && -f "$3" && -f "$4" ]]
  test_args=(integration-tests/upgrade.mjs "$1" "$(realpath -- "$2")" "$(realpath -- "$3")" "$(realpath -- "$4")")
elif [[ $# == 2 && $1 == --first-move ]]; then
  [[ -d "$2/.git" ]]
  test_args=(integration-tests/first-move.mjs "$(realpath -- "$2")")
else
  [[ $# == 1 && -x "$1/carrot-web" && -x "$1/carrot-collector" && -x "$1/carrot-vision" && -x "$(dirname "$0")/../out/native/publisher" ]]
  test_args=(integration-tests/boot.mjs "$(realpath -- "$1")")
fi
cd "$(dirname "$0")/.."

umask 077
work=$(mktemp -d /tmp/cw-test-XXXXXXXX)
trap 'rm -rf -- "$work"' EXIT
netns=$(readlink /proc/self/ns/net)
mountns=$(readlink /proc/self/ns/mnt)
isolate=(unshare --net --mount --propagation private --pid --fork --kill-child --mount-proc)
uid=0 gid=0
if (( EUID != 0 )); then
  # Ubuntu runners may restrict unprivileged user namespaces. Probe before
  # starting the test so a failing scenario never causes a privileged retry.
  if "${isolate[@]}" --map-root-user true 2>/dev/null; then
    isolate+=(--map-root-user)
  else
    isolate=(sudo -n "${isolate[@]}")
    uid=$(id -u)
    gid=$(id -g)
  fi
fi

"${isolate[@]}" /bin/bash -euc '
  work=$1 netns=$2 mountns=$3 uid=$4 gid=$5 tools=$6
  shift 6
  export PATH=/usr/sbin:/usr/bin:/sbin:/bin
  [[ $$ == 1 && $(readlink /proc/self/ns/net) != "$netns" && $(readlink /proc/self/ns/mnt) != "$mountns" ]]
  ip link set lo up
  ip addr add 192.0.2.10/32 dev lo
  ip addr add 192.0.2.12/32 dev lo  # replacement lease, .11 stays unassigned
  mount -t tmpfs -o nodev,nosuid,noexec tmpfs /dev/shm
  prefix=${work##*/}
  install -d -m 700 -o "$uid" -g "$gid" "/dev/shm/msgq_$prefix"

  # Only namespace setup needs privileges. Keep the original Node toolchain.
  drop=(setpriv --no-new-privs --bounding-set=-all)
  if (( uid != 0 )); then
    drop+=(--reuid "$uid" --regid "$gid" --clear-groups)
  fi
  exec "${drop[@]}" env -i PATH="$tools" SIMULATION=1 OPENPILOT_PREFIX="$prefix" \
    CARROT_WEB_ORIGINAL_NETNS="$netns" CARROT_WEB_PORT=7000 CARROT_WEB_TRIAL="$work" \
    CARROT_WEB_PID_FILE="$work/watch.pid" CARROT_WEB_LOCK_FILE="$work/watch.lock" \
    CARROT_WEB_BOOTSTRAP="$work/bootstrap/carrot-web" \
    timeout -k 5s 300s node "$@" "$work"
' boot "$work" "$netns" "$mountns" "$uid" "$gid" "$PATH" "${test_args[@]}"
