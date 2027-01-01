# Signal tracker

The production road camera observer uses this port on Linux AArch64 at
1344 × 760. The Python adapter calls the installed OpenCV for the same image
primitives as the reference. Other geometries, comparison sessions and load
failures use the Python tracker. A processing error discards the frame and
starts a fresh Python session. Core affinity and scheduling remain owned by
the observer.

The dim-lamp path requires current stopped-in-Drive vehicle data. Supplemental
confirmations go to the display. The start and prepare transports retain the
base tracker states and original raw evidence. A verified red during a D stop
raises the sleep controller's target from 50% to 70% of one core for at most
600 ms after the last matching red, ending earlier on green or invalid data.
The maximum input rate remains 20 Hz.

## Build and verify

Use Rust 1.94.1, edition 2021, with the aarch64-unknown-linux-gnu standard
library and a compatible linker (release build uses Zig cc targeting
aarch64-linux-gnu.2.28). No Cargo dependencies. From the repository root on
a native Linux build machine run the following commands.

```sh
pkg=tools/signal_analysis/rust_exact
rustc --edition 2021 --test -O "$pkg/lib.rs" -o /tmp/signal-tests
/tmp/signal-tests
rustc --edition 2021 --crate-type cdylib -C opt-level=3 -C panic=abort -C strip=symbols \
  "$pkg/lib.rs" -o /tmp/libsignal_tracker.so
SIGNAL_RUST_LIB=/tmp/libsignal_tracker.so python -m pytest "$pkg"
```

For cross compilation add `--target aarch64-unknown-linux-gnu` and
`-C linker=<target-linker>` to the library build. Run native tests on the
matching target. Ship the tested ARM file under `prebuilt/aarch64/` and
update `ARM_SHA256` in `runtime.py` from its SHA-256 digest. Check that the
file is tracked as a binary Git blob. Devices do not need a Rust toolchain.
