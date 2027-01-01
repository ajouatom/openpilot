#!/usr/bin/env bash
# PC (WSL) only, after optimized-prebuild's cross tools exist. Builds the comma's
# Modern onroad library from this checkout and stages it for the release commit:
#   rust/tools/build_onroad.sh [TARGET_DIR]
# Without it in the checkout CarrotUiRenderer=1 keeps the previous screen.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
B=${OPTIMIZED_PREBUILD:-$HOME/optimized-prebuild}
target=aarch64-unknown-linux-gnu
out=openpilot/selfdrive/ui/onroad_native/prebuilt/aarch64
export PATH="$HOME/.cargo/bin:$PATH" RUSTUP_TOOLCHAIN=1.94.0 CARGO_NET_OFFLINE=true
export CARGO_TARGET_DIR=${1:-$B/target-onroad} CARGO_INCREMENTAL=0
export CARGO_PROFILE_RELEASE_DEBUG=0 CARGO_PROFILE_RELEASE_STRIP=symbols
export LD_LIBRARY_PATH="$B/cross/usr/lib/x86_64-linux-gnu"
export CC_aarch64_unknown_linux_gnu="$B/tools/arm-cc" CXX_aarch64_unknown_linux_gnu="$B/tools/arm-cxx"
export AR_aarch64_unknown_linux_gnu="$B/cross/usr/bin/aarch64-linux-gnu-ar"
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER="$B/tools/arm-cc"
(cd openpilot/selfdrive/ui/onroad_native && cargo build --release --locked --offline --target $target -p app)
mkdir -p $out
cp "$CARGO_TARGET_DIR/$target/release/libcarrot_onroad.so" $out/
# What startup-ui's find_library checks.
python3 - "$out" <<'PY'
import hashlib, json, pathlib, sys
out = pathlib.Path(sys.argv[1])
assets = out.parents[1] / 'assets'
manifest = {'abi': 3,
            'assets': sorted(p.relative_to(assets).as_posix() for p in assets.rglob('*') if p.is_file()),
            'files': {'libcarrot_onroad.so': hashlib.sha256((out / 'libcarrot_onroad.so').read_bytes()).hexdigest()}}
(out / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', newline='\n')
PY
git add -f $out/libcarrot_onroad.so $out/manifest.json
ls -l $out
