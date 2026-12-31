# device-inputs

`rust/tools/device_build.sh` unpacks these on the device, so a branch that was received with Git builds with no network.

- `sdk`: Rust 1.94 for aarch64, vendored crates and the FFmpeg, OpenCV, raylib, capnp, libyuv, Eigen and ONNX Runtime SDKs. Unpacked outside the checkout.
- `recog`: the carrot recognizer for the Jetlink App (`openpilot/selfdrive/carrot/xiaoge/assets/recog/`): a lane model and an obstacle model. Optional.
- `assets`: fixed runtime files that are not compiled here: converted models, shared libraries and Panda firmware. Unpacked into the checkout. `rust/tools/model_export/work_groups.py` then sets the measured GPU work group sizes of the 1344x760 CD210 and driver monitoring models.
- `arm64`: what AGNOS 20.8 lacks. `zstd` is a static decoder (`zstd.c` with the vendored zstd 1.5 decompressor) that reads only these bundles. `libx264.so.164` is Ubuntu 24.04's `libx264-164` 2:0.164.3108+git31e19f9-1 (GPL-2+, `LICENSE.x264`; source: that Ubuntu source package). `tools.tar.zst` holds `libclang` 20 and `cmake` with its libraries from Ubuntu 24.04, licences included; with the clang 20 of the OS they build this branch on the device.

The bundles are split because GitHub rejects files over 100 MB. Regenerate them when `rust/Cargo.lock`, a model or a library changes; `MANIFEST` selects when a device unpacks them again.
