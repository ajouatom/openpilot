#!/usr/bin/env bash
# Build the program that a device runs for Carrot Vision. AGNOS has no libstdc++ to rely on.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../../vision"
# With CARROT_ONROAD_PC=1 the program would lack the camera and the encoder of the device.
unset CARROT_ONROAD_PC
CXXSTDLIB_STATIC=1 cargo build --locked --release -p device --bin carrot-vision
readelf --dynamic "${CARGO_TARGET_DIR:-target}/release/carrot-vision"
