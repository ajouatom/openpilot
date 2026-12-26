#!/usr/bin/env bash
# Run after deploy/build-native.sh --candidate and staging the matching package.
set -euo pipefail
[[ $# == 1 && $(uname -s) == Linux && $(uname -m) =~ ^(x86_64|aarch64)$ && ! -e /TICI ]]
package=$(realpath "$1")
cd "$(dirname "$0")/.."
[[ -x "$package/carrot-web" && -x "$package/carrot-collector" && -x "$package/carrot-vision" && -x out/native/publisher ]]

umask 077
work=$(mktemp -d /tmp/cw-test-XXXXXXXX)
queue="/dev/shm/msgq_${work##*/}"
# Only take ownership of a newly created namespace, including on name collision.
if ! mkdir -- "$queue"; then
  rmdir -- "$work"
  exit 1
fi
trap 'rm -rf -- "$work" "$queue"' EXIT
timeout -k 5s 45s node integration-tests/candidate.mjs "$package" "$work"
bash integration-tests/device-queue.sh "$package/carrot-collector"
