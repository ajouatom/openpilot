# Parallax V4.2.25 for Carrot Cruise

[Upstream V4.2.25](https://github.com/commaai/openpilot/commit/447460e7c6281ad2551ccdf8ced7885c07cc6279) was trained with additional recent drives and driver takeovers. Extra wide and cabin window inputs are for the optional shadow comparison only. Carrot runs Parallax without a map. NOO v8 keeps its separate route input. The model may change lanes or turn unexpectedly and may take an exit from the wrong lane. Carrot does not issue blinker or reverse requests. Training uses a warm start for Big features and a request loss weight of 0.1 in both stages. Assisted driving is excluded from the personal dataset. The long-standstill rule applies only to personal training. US samples account for half of the fleet data in base training. The opt-in NOO study still evaluates V4.2.7 separately. The vision ONNX, feature layout and control eligibility are unchanged. Update both devices together. The standard and NOO v8 packages require `carrot_parallax_v4225_bsd` and `carrot_springbock_noo_v8_px4225_bsd`, respectively. The 2,214 floats in the reply include 144 scene values. Watch for highway lane drift and failure to stop for pedestrians.

## Map input

The upstream Navigation Alpha encoder uses the car’s GPS position and course, including when no destination is set. It takes three 256×256 channels and 45 values, including seven for joining a route. It produces a 192-value feature. The Jetlink interface has no Navigation Alpha source or switch. Both hosts pass no map to the head, which skips the map term entirely. Do not substitute the NOO v8 raster or a vector of zeros. The optional encoder is covered by the upstream training fixtures.

## Missing camera frames

The [source frame fix](https://github.com/commaai/openpilot/commit/0417b2f2582d4ea9cbafdf45c918433bc19414ed) keeps the ID and timestamp of the most recent real input across a gap within the configured limit. A context that bridges two missing frames now uses the real frame before the gap for its history. Both Jetson hosts still bridge at most one missing frame. With two consecutive frames missing, they reset the context and warm up again. The model weights and USB format are unchanged.

## Historical V4.0.4 implementation notes

The original Jetson port used [V4.0.4](https://github.com/commaai/openpilot/tree/b43d63c7445146d9334602700d62ec3a21ff8323/openpilot/selfdrive/modeld/parallax) under the upstream MIT license. Its seed 43 head, statistics and context use the same camera projection as v3.5. The signed host bundle determines the policy version. The vision ONNX and 2,070-float reply are unchanged. The host computes the plan locally. The standard UI still displays the original model path.

While Drive is selected and the inputs are fresh, valid mode 1/2/3 sessions can keep history during disengagement, manual pedals or stationary hold. These history frames cannot emit a control candidate. Missing or stale inputs reset the stream. Filtering residue down to -0.002 m/s counts as zero only at standstill in Drive with exactly zero raw wheel speed. Speed and pedal gates remain in the controller.

## Inputs and heads

The comma extracts two calibrated 80×80 wide-camera luma strips during warp preparation. A single lookup combines 2×2 downsampling and luma conversion. The Jetson encodes the strips from the source frame and ten frames earlier. A missing side token can use the most recent preceding token within four frames. This never reuses a driving command. By default, the comma sends masked log-mel features from the last 1.6 seconds over USB while building Parallax inputs. No raw samples or driver-camera frames are forwarded by this path. Missing, stale or fully masked audio contributes zero. Set CARROT_PARALLAX_AUDIO=0 before modeld starts to disable this input.

The V4.0.4 head uses camera features, motion history, turn signals, wide-camera side tokens and optional audio features. It ignores Big's plan and lane lines. The v3 archive is still needed for shared geometry statistics. Only V4.0.4 runs for Parallax. Both peers must negotiate the V4.0.4 capability. The compact reply carries no distance plan, blinker or reverse requests.

## Signed release

Select Springbock and set Carrot Cruise Mode to 1, 2 or 3 before rebooting both devices. The comma freezes the matching Parallax release for this boot. On a compatible Jetson the existing boot updater verifies and stages the signed server and ONNX. Leave the vehicle parked and disengaged until the model is ready. Mode 0 stops policy requests immediately and restores ordinary Springbock on the next joint boot. Other model choices and the eGPU graph are unchanged.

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

The Jetson runs the camera graph and the NumPy policy. Both peers must negotiate carrot_parallax_v404 on Jetlink v2. The 12 standard input floats are followed by 10 motion floats, including the exact camera frame and timestamp in 16-bit limbs. A presence flag, 6,400 pixel pairs, 2,048 audio features and 16 validity flags follow. The extra 33,860 bytes per frame are zero-filled for absent sensors. The Jetson checks all 22,040 outputs and updates its recurrent state before returning 2,066 standard floats and four action fields (mode, acceleration, curvature, stop). A zero packet clears history, wire mode 0 with a timestamp updates history only and mode 1 returns zero policy curvature. Raw prediction diagnostics see only the compact reply. No hidden outputs are reconstructed on the comma. Validate throughput including real camera processing, USB, both controllers and fallback transitions on a closed test bench before enabling experimental control. The synthetic tests do not establish real-world driving performance.
