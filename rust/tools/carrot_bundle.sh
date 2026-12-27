#!/usr/bin/env bash
# PC only. Puts the device files that .github/workflows/carrot-bundle.yaml built
# into this checkout, for a commit:
#   git push origin HEAD:refs/heads/bundle/NAME     # starts the build
#   rust/tools/carrot_bundle.sh RUN_ID              # after it finished
# Rebuild whenever carrot_settings.json, the cereal schemas, webapp, vision or
# onroad_native change: a device refuses a Carrot Web package whose settings
# catalog differs from the checkout and then runs the previous web.
set -euo pipefail
run=$1
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
gh run download "$run" -R bin9208/openpilot-rust -D "$work"
onroad=openpilot/selfdrive/ui/onroad_native/prebuilt/aarch64
web=openpilot/selfdrive/carrot/web_prebuilt/aarch64
mkdir -p "$onroad" "$work/new"
cp "$work"/onroad-aarch64/{libcarrot_onroad.so,manifest.json} "$onroad/"
python3 openpilot/selfdrive/ui/onroad_native/tools/input_hash.py --arch aarch64 check "$onroad"
tar -xf "$work/web-aarch64/web_prebuilt.tar" -C "$work/new"
want=$(sha256sum < openpilot/selfdrive/carrot_settings.json | cut -d' ' -f1)
grep -q "\"carrot_settings.json\": \"$want\"" "$work/new/package/manifest.json" ||
  { echo 'the package was built from other settings; push and build again' >&2; exit 1; }
rm -rf "$web"
mkdir -p "$(dirname "$web")"
mv "$work/new" "$web"
chmod 755 "$web"
git add -f -A "$onroad" "$web"
git status --short -- "$onroad" "$web" | tail -5
