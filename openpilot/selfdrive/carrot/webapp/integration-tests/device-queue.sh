#!/usr/bin/env bash
# The collector's device namespace, on a PC. A disposable root carries the device
# markers and a synthetic publisher's queues under their vehicle names.
set -euo pipefail
[[ $# == 1 && -x $1 && $(uname -s) == Linux && ! -e /TICI && ! -e /AGNOS ]]
collector=$(realpath -- "$1")
cd "$(dirname "$0")/.."
publisher=$(realpath out/native/publisher)
[[ -x $publisher ]]
umask 077
work=$(mktemp -d /tmp/cw-test-XXXXXXXX)
trap 'rmdir -- "$work"' EXIT
isolate=(unshare --net --mount --propagation private --pid --fork --kill-child --mount-proc)
# Same probe as boot.sh. Some runners restrict unprivileged user namespaces.
if "${isolate[@]}" --map-root-user true 2>/dev/null; then
  isolate+=(--map-root-user)
else
  isolate=(sudo -n "${isolate[@]}")
fi
timeout -k 5s 60s "${isolate[@]}" python3 -I -B integration-tests/device-queue.py "$collector" "$publisher" "$work"
