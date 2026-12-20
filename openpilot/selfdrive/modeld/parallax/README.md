# Parallax for Carrot Cruise

By default the Jetson uses [Personal v3.10.4](https://github.com/commaai/openpilot/tree/c64cb37e95da90a6a46395b884cf7dee0224ac0c/openpilot/selfdrive/modeld/parallax) under the upstream MIT license. Its seed 43 head, statistics and context use the same camera projection as v3.5. The signed host bundle determines the policy version. The vision ONNX and 2,070-float reply are unchanged. The host computes the plan locally. The standard UI still displays the original model path.

While Drive is selected and the inputs are fresh, valid mode 1/2/3 sessions can keep history during disengagement, manual pedals or stationary hold. These history frames cannot emit a control candidate. Missing or stale inputs reset the stream. Filtering residue down to -0.002 m/s counts as zero only at standstill in Drive with exactly zero raw wheel speed. Speed and pedal gates remain in the controller.

## Inputs and heads

For v3 the comma extracts two calibrated 80×80 wide-camera luma strips during warp preparation. A single lookup combines 2×2 downsampling and luma conversion. The Jetson encodes the strips from the source frame and ten frames earlier. A missing side token can use the most recent preceding token within four frames. This never reuses a driving command. The optional microphone path is disabled by default. For an offline bench with permission, CARROT_PARALLAX_AUDIO=1 at modeld startup enables transmission of masked log-mel features. No raw samples or driver-camera frames are forwarded by this path.

[V4.0.2](https://github.com/commaai/openpilot/commit/58889e870c3fd43338eef8025ca637664b3709ff) is available as an opt-in Jetson head and for offline evaluation. Training includes all driver takeovers with matching V4 inputs. At standstill the target curvature comes from the steering wheel position 250 ms later. V4 uses a different context and ignores Big's plan and lane lines. The comma skips extra side strips and microphone processing for V4. The compact reply carries no distance plan, blinker or reverse requests.

## Signed release

Select Springbock and set Carrot Cruise Mode to 1, 2 or 3 before rebooting both devices. The comma freezes the matching Parallax release for this boot. CarrotParallaxV4 defaults to 0 for the existing v3 release. A value of 1 selects parallax-v4-release.json with the same camera model and its own signed runtime. The V4 client checks the server commit and V4 weights capability before accepting the connection. V4 tags history, longitudinal and dual-axis modes as 4020, 4021 and 4022. Predictions must echo the requested version and axes. A head change clears temporal state. The modelV2 parallaxHead field identifies an accepted candidate, while carControl actuators.parallaxActive reports actual selection. On a compatible Jetson the existing boot updater verifies and stages the signed server and ONNX. Leave the vehicle parked and disengaged until the model is ready. Mode 0 stops policy requests immediately and restores ordinary Springbock on the next joint boot. Other model choices and the eGPU graph are unchanged.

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

For this graph only, the Jetson builder uses a 256 MiB workspace and optimization level 1. The earlier Orin Nano Super test covered the camera graph. The new sensor path still needs an end-to-end timing check on hardware.

The Jetson runs the camera graph and the NumPy policy. Both peers must negotiate carrot_parallax_v3104 on Jetlink v2. The 12 standard input floats are followed by 10 motion floats, including the exact camera frame and timestamp in 16-bit limbs. A presence flag, 6,400 pixel pairs, 2,048 audio features and 16 validity flags follow. The extra 33,860 bytes per frame are zero-filled for absent sensors. The Jetson checks all 22,040 outputs and updates its recurrent state before returning 2,066 standard floats and four action fields (mode, acceleration, curvature, stop). A zero packet clears history, wire mode 0 with a timestamp updates history only and mode 1 returns zero policy curvature. Raw prediction diagnostics see only the compact reply. No hidden outputs are reconstructed on the comma. Validate throughput including real camera processing, USB, both controllers and fallback transitions on a closed test bench before enabling experimental control. The synthetic tests do not establish real-world driving performance.
