# Parallax Personal v3.5 for Carrot Cruise

The NumPy model, projection, history and weights come from [commaai/openpilot 6563ce6679](https://github.com/commaai/openpilot/tree/6563ce667980c0b7c8ef346bc1205df4d04dee14/openpilot/selfdrive/modeld/parallax) under the repository MIT license. This checkpoint uses seed 11 after Fleet v3.1 and personal fine-tuning. The host uses the existing traffic_convention input from driver monitoring for the fifth signal feature, with no change to USB payload size. The filenames follow upstream. No vehicle-specific training is included.

## Signed release

Select Springbock and set Carrot Cruise Mode to 1 or 2 before rebooting both devices. The comma freezes the matching Parallax release for this boot. On a compatible Jetson the existing boot updater verifies and stages the signed server and ONNX. Leave the vehicle parked and disengaged until the model is ready. Mode 0 stops policy requests immediately and restores ordinary Springbock on the next joint boot. Other model choices and the eGPU graph are unchanged.

For production, omit the local experiment flag from the host build, sign the immutable release with sign_release.py, and publish only the verified artifacts. The local override below takes precedence on explicitly provisioned development units.

## Offline build

Use the reviewed Springbock ONNX from the Jetson catalog. The exporter checks the complete source digest, checkpoint, projection and intermediate tensor shapes. It appends four padding values after the 18,452 public outputs, then 3,072 projected features and 512 summary values. The recurrent outputs stay unchanged. The resulting model must match the entire parallax.json pin.

From a clean committed checkout with ONNX 1.23.2, run the following in a development environment.

~~~sh
python -m openpilot.selfdrive.modeld.parallax.vision.export spring.onnx parallax.onnx
python tools/jetlink/build_host_bundle.py host.tar.gz --local-experiment --model-spec openpilot/selfdrive/modeld/model_catalog/parallax.json
python tools/jetlink/prepare_local_experiment.py --model parallax.onnx --bundle host.tar.gz --output package
~~~

Use the existing protected local experiment mechanism only on a test bench. The Jetson must already have the matching root-registered profile. The comma client recognizes an exact copy of model_catalog/parallax-local.json named parallax-jetson.json in the model selection directory at boot, only with Springbock selected. Remove this opt-in for the next boot to restore the stock signed profile. The local override never changes N16 Nav.

## Test scope

Use the modeld test_carrot_parallax suite and the Hyundai longitudinal controller tests. The model keeps the stock action and adds a control candidate on eligible frames. A short hole may advance input history on the next tick. No previous command is held. At least 31 consecutive observations are needed after reset. Results after the 50 ms inference budget are rejected, which cannot undo time spent computing them.

For this graph only, the Jetson builder uses a 256 MiB workspace and optimization level 1. The parked Orin Nano Super test also passed the installed boot updater's engine build, finite output checks and USB handoff.

The Jetson runs the camera graph and the NumPy policy. Both peers must negotiate carrot_parallax_v1 on Jetlink v2. The 12 standard input floats are followed by 10 motion floats, including the exact camera frame and timestamp in 16-bit limbs. The Jetson checks all 22,040 outputs and updates its recurrent state before returning 2,066 standard floats and four action fields (mode, acceleration, curvature, stop). Mode 0 clears the policy history and mode 1 returns zero policy curvature. Raw prediction diagnostics see only the compact reply. No hidden outputs are reconstructed on the comma. Validate throughput including real camera processing, USB, both controllers and fallback transitions on a closed test bench before enabling experimental control. The synthetic tests do not establish real-world driving performance.
