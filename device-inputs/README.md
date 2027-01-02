# device-inputs

`rust/tools/device_build.sh` unpacks these on the device, so a branch that was received with Git builds with no network.

- `sdk`: Rust 1.94 for aarch64, vendored crates and the FFmpeg, OpenCV, raylib, capnp, libyuv, Eigen and ONNX Runtime SDKs. Unpacked outside the checkout.
- `recog`: the carrot recognizer for the Jetlink App (`openpilot/selfdrive/carrot/xiaoge/assets/recog/`): a lane model and an obstacle model. Optional.
- `tlight`: the NOO traffic light recognizer for the Jetlink App (`openpilot/selfdrive/carrot/xiaoge/assets/tlight/`): a light detector and a colour classifier, from the training PC's `noo/tl_deploy.py export` (12-15). Optional.
- `assets`: fixed runtime files that are not compiled here: converted models, shared libraries and Panda firmware. Unpacked into the checkout. `rust/tools/model_export/work_groups.py` then sets the measured GPU work group sizes of the 1344x760 CD210 and driver monitoring models.

The bundles are split because GitHub rejects files over 100 MB. Regenerate them when `rust/Cargo.lock`, a model or a library changes; `MANIFEST` selects when a device unpacks them again.
