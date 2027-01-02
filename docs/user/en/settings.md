# Understanding Settings


Speed/distance display and entry follow the device metric preference. See [units and cruise long-press behavior](speed-deceleration.md).

[한국어](../ko/settings.md)

With **phone voice** in CarrotAssist 0.2.8, say “Find acceleration settings.” After granting setting access once on the device, say “Set acceleration setting zero to 240.” Direct commands work without ChatGPT or MCP registration. In the same voice session, you can follow a search with “Set the first one to 240”. [Phone voice instructions](carrot-assist.md)

Android [CarrotAssist](carrot-assist.md) uses ChatGPT to find, explain and open settings. Separate device and ChatGPT authorization enables live reads and changes. With relay0.7.3, a clear setting/value or adjustment command applies after bounds checks without another question. For example, “Set acceleration setting 0 to 240” produces a short result after verified storage. Ambiguous requests and AI-recommended values require clarification; out-of-range values are rejected. Supported driving settings follow the same procedure while driving. Only initial authorization requires stationary/disengaged state; each setting keeps its existing activation timing.

ChatGPT action approval is separate from device permission. Users who do not want repeated prompts can choose **ChatGPT Settings → Plugins → CarrotAssist → Permissions → Allow all actions** in their own account. This covers all actions authorized for this plugin; CarrotAssist cannot select it automatically. If old confirmation instructions remain, use **Refresh tools → new conversation**, not a fresh pairing code. To talk while touching the web, start background voice in the full ChatGPT app and return to CarrotAssist using the [documented steps](carrot-assist.md).

Experimental lane-change and cruise set-speed requests within the same voice conversation need separate **Allow voice lane-change and set-speed commands** permission on both sides. Setting access never expands automatically. Settings retain internal current-value/bounds checks and readback; driving commands follow separate execution conditions. See the [continuous voice guide and supported conditions](carrot-assist.md).

In CarrotAssist 0.2.4, drag the orange microphone to keep it in your preferred position. Tap to verify the current Carrot Web account link and online status, then open the default assistant overlay. If verification fails, choose **Check again** or **Open assistant only**. Invoking the assistant directly with the phone’s side key skips the app’s startup check. From 0.2.5 the greeting announces an available device Git update. With updated Carrot Web and Tools access, say “Open Naver Map” to launch the installed phone app. Version 0.2.6 supports direct turn-signal settings and left/right lane requests without ChatGPT registration on phones with on-device speech recognition.

Voice Tools operations require separate **Allow Tools panels and actions** permission. The [CarrotAssist guide](carrot-assist.md) covers backup/restore screens, confirmed GitPull/restart jobs, and separate first-installation and reconnection steps. Paste authorization codes into the device approval webpage, never a voice conversation.

> [!NOTE]
> This is the canonical English user guide maintained with the `carrot-wip` code. When user-visible behavior changes, update this document together with the related code and tests.

Use **Carrot Web** to view and change all carrotpilot-specific settings. The device settings screen remains useful for Wi-Fi, device information, standard openpilot toggles, and software updates. Parameters defined by `carrot_settings.json` belong in the **Settings** screen in Carrot Web.

An accelerometer-detected suspected horizontal impact of at least 1.5g displays a warning and a ten-second cancellation notice. Without a touch, it saves `OpenpilotEnabledToggle` OFF and reboots into Dashcam mode, preventing control until manually enabled again. See [detection, cancellation, recovery, and recording interruption](dashcam-log-sharing.md#automatic-dashcam-mode-after-a-suspected-impact).

> [!IMPORTANT]
> **Current support status**
>
> - Supported settings interface: **Carrot Web**
> - CarrotMan: not supported as a user app or external integration
> - CarrotLink: not supported
> - Older CarrotMan or CarrotLink connection instructions no longer describe the current workflow
>
> A `carrotMan` name may still appear inside code or messages. It does not mean that the former user app is supported.

## Connecting to Carrot Web

1. Connect the comma device and your phone or computer to the same network.
2. Open `http://DEVICE-IP:7000` in a browser.
3. Select **Settings** from the top menu.

For example, if the device IP is `192.168.0.25`, open:

    http://192.168.0.25:7000

See [Carrot Web](https://github.com/ajouatom/openpilot/wiki/Guide-Carrot-Web) for connection troubleshooting and an overview of the other screens.

### Web layout defaults

On a fresh install, `Tools > Web Settings > Layout` starts with **Area 1 full screen** in both orientations: Area 1 is **Carrot Vision** and Area 2 is **Carrot Navi**. **Default** restores both orientations to Area 1 full screen with Carrot Vision in Area 1 and Carrot Navi in Area 2. See [Carrot Web layout](carrot-web.md#layout) for the per-screen details.

To view the route on the live Drive page, select **Mapbox Map** for Area 2 and choose **Split** or **Area 2 full screen**.

## Using the Settings screen

Carrot Web provides:

- **Category navigation** through category, group, and section
- **Search** by display title or parameter name
- **Favorites** by pressing and holding an item
- **Profiles** to save and restore named groups of values
- **Compare** to inspect a profile or backup before applying it
- **Reset** to restore the defaults of a fresh installation
- **File and QR backups** are available on the tools screen. Restoring an older backup preserves the route sequence. [Five counters stay on the device](carrot-web.md#settings-backup-and-restore).

A full reset or a backup from another vehicle can change many values at once. Save the current settings as both a profile and a file first.

### Per-setting detailed guides

Select the body of a setting, outside its value control, to open its detail screen. The information box below the existing setting box always shows **Description**, **Popular**, and **History** tabs, with **Description** selected by default. A tab remains available and shows an empty state when it has no data.

- **Description** first uses the setting guide for the current language from the validated GitHub published content.
- Content is shown only when both the published index and guide-page hashes match.
- If the request or validation fails, Carrot Web uses the last validated browser copy.
- If neither a validated remote version nor a validated browser copy exists, it shows an empty state instead of using an on-device document.
- **Popular** shows the collected value distribution as a reference, not as a recommendation.
- **History** shows the latest three changes first and offers the full history when more records exist.
- Network or documentation processing failures do not disable viewing or changing the setting.
- Korean and English Carrot Web sessions use their matching guide language.
- Until a Chinese guide exists, Chinese titles and short descriptions remain Chinese while the detailed panel explicitly falls back to English.
- In the GitHub Wiki sidebar, `User Guide > Understanding Settings > All Settings` follows
  Carrot Web's Korean menu hierarchy and order. The central settings catalog remains the
  multilingual Korean, English, and Chinese directory.

The information box stays vertically below the existing setting box in both portrait and landscape layouts. Multiplier and default actions keep their existing position and behavior inside the setting box.

Validated published guides are generated against the current setting code's defaults, ranges, and options. If a short catalog description and the detailed guide differ, diagnose the issue together with the current branch's setting code.

## Reading values and defaults

Each entry in `carrot_settings.json` contains:

| Field | Meaning |
|---|---|
| `name` | Unique name used by the code and Params |
| `title` | Title shown in Carrot Web |
| `descr` | Direction of adjustment, mode numbers, and cautions |
| `min` / `max` | Allowed range |
| `unit` | Suggested size of one change. In the new Carrot Web, `+` and `-` move by the `x1` to `x100` shown on the button |
| `default` | Value of a fresh installation, restored by `Default` and reset |

### The current value comes first

For a 2026 Staria EV, use `Hyundai Staria EV 2026` in vehicle selection. Existing Staria selections are not migrated automatically; check HDA2 and camera SCC settings separately against the vehicle wiring. See [vehicle selection](carrot-web.md#tools-page).

Persistent values stored on the device may remain after an update. Record the value currently shown by your device before relying on the JSON `default`, a number in a title, or another user's value.

A catalog default is not a recommended tune for every vehicle. Vehicle tuning, existing Params, and the branch from which the device was updated can all affect the starting value.

### Check the scale and unit

| Display example | Stored value | Effective value |
|---|---:|---:|
| `TFollowGap1 x0.01s` | `110` | 1.10 seconds |
| `SteerActuatorDelay` | `30` | 0.30 seconds |
| `LateralTorqueAccelFactor x0.001` | `2500` | 2.500 |
| `StopDistanceCarrot` | `550` | 5.50 m (550 cm) base value |
| Percentage `%` | `105` | 105% |

Ignoring `x0.01`, `x0.001`, `cm`, `km/h`, or `%` can make a value appear one hundred or one thousand times larger than it really is.

## Settings map

The current `carrot_settings.json` contains **289 parameters**. The first screen lists only the main settings; 157 settings that are rarely changed are folded under a related one. Where a row shows **Details (count)**, tap it or the row to open them. The new Carrot Web lists the folded settings by name below the row.

A setting that does nothing on the current car and device is not listed. The car is known from the last drive (brand, CAN-FD or not, angle or torque steering, openpilot longitudinal or not, and so on), the device as C4 or C3. An IONIQ 5 PE with a C4, for example, lists about 90 rows and no torque-steering or Tesla settings. A car that has not been driven yet, or is only recorded as a dashcam, hides nothing because of the car.

**Search** still finds a hidden setting and marks it `No effect on this car or device`. Stored values, backup and restore, profiles, favorites and history are unchanged. A value that still blocks something on a car that does not use it (such as `CanfdBlinkerKick`) stays listed while it is not the default. Settings for devices plugged in later, such as a Jetson or a B1, stay listed without the device.

The counts below include folded and hidden settings.

| Category | Count | Groups |
|---|---:|---|
| Driving control | 190 | Startup and auto, Tesla, buttons and presets, steering, speed and deceleration, cruise and following gap |
| Vehicle and hardware | 26 | Hyundai/Kia, indicator control, CAN FD/HDA, radar, driver monitoring, vehicle assistance, device hardware |
| Display | 34 | Information, path, brightness/on-road view, external HUD |
| System | 8 | Recording/power, camera, network/map, sound, software |

This branch's own [Joongyu Lab](#joongyu-lab) menu (31 settings) comes first among the settings categories and is split into Turnlight Settings, Cruise & Speed, [CAN-FD] Blind-Spot Camera and Device.

## Joongyu Lab

`Joongyu Lab` is this branch's own menu: it holds the 31 settings below. Only `VirtualShiftTest` and `VirtualShiftFeel` are new; the others were moved here from their former menus, and their explanations stay where they were. See [Indicator Control](#indicator-control), [Automatic turn signals](#automatic-turn-signals-supported-vehicles) and [lane changes](lane-change.md) for Turnlight Settings, [Stop & go assist](#stop-go-assist) for the three stop & go settings, [virtual gear shift](#virtual-shift) and [Vehicle and hardware](#vehicle-and-hardware) for the blind-spot camera; for [CCNC] Lane change hold, `AutoRoadSpeedOnEngage`, `PaddleSignalPriority`, `GpsSpeedCalib` and Device, see the descriptions in the Carrot Web settings screen.

| Menu | Settings |
|---|---|
| Turnlight Settings > [CAN-FD·CAN] Kick — blink when steering across a lane line | `CanfdBlinkerKick` with its details `CanfdBlinkerKickMode`, `CanfdBlinkerKickModelMode`, `CanfdBlinkerSpas2Only`, `CanfdBlinkerKickNoLever`, `CanfdBlinkerKickNoStock`, `CanfdBlinkerKickTest` |
| Turnlight Settings > [CAN-FD] External device Jetson·B1 | `AutoBlinkerControl`, `ManualLaneChangeIndicator`, `ManualTurnIndicator`, `ModelDesireIndicator`, `ModelPathIndicator` |
| Turnlight Settings > [CAN-FD] Lever reading (0x3C1) | `BlinkerLatchedTurn`, `LeverTurnIntent`, `LaneChangeLeverWait` |
| Turnlight Settings > [CCNC] Lane change hold | `TunnelLaneChangeHold`, `RoundaboutLaneChangeHold` |
| Cruise & Speed | `AutoRoadSpeedOnEngage`, `PaddleSignalPriority`, `StopGoLongAssist`, `StopGoStopStrength`, `StopGoStartStrength`, `GpsSpeedCalib` |
| [CAN-FD] Blind-Spot Camera | `CanfdBvmReverse`, `CanfdBvmView`, `CanfdBvmAltTime` |
| Device | `ScreenOn`, `RadarCutInLoadShed`, `ObdBleDongle`, `VirtualShiftTest`, `VirtualShiftFeel` |

With `AutoRoadSpeedOnEngage` on (off by default), `RES/+` engages at the road speed limit and `SET/-` at the current speed. On a ramp or at a junction `RES/+` keeps the current speed of a faster car. With no known limit `RES/+` goes by the kind of road: 100 km/h on a motorway, 50 at a junction or on an ordinary road, 40 on a ramp and 30 in a rest area (only cars whose stock navigation reports it).

## Driving control

These 190 settings can affect driving behavior. Change one item at a time.

<a id="start-auto"></a>
### Startup and auto — 9 settings; Tesla — 18 settings

| Section | Parameters | Purpose |
|---|---|---|
| Startup | `AlwaysLateral`, `AutoEngage`, `DisableMinSteerSpeed` | Always-on lateral control, automatic engagement, and low-speed steering limits |
| Driving > Tesla > Tesla Features | `TeslaAutoTurnSignals`, `TeslaCanTrafficStop`, `TeslaManualLaneSignals`, `TeslaModelDesireSignals`, `TeslaModelPathSignals`, `TeslaAutoSpeedLimit`, `TeslaSpeedSync`, `TeslaDashSpeed`, `TeslaWheelHoldAction`, `TeslaStalkHoldAction`, `TeslaWheelLeftTap`, `TeslaWheelRightTap`, `TeslaWheelLeftHold`, `TeslaWheelRightHold`, `TeslaStalkHalfTap`, `TeslaStalkFullTap`, `TeslaBlindspotAlert`, `TeslaBlindspotMuteStopped` | [Tesla options](tesla.md), default off; restart required |
| Auto cruise | `AutoCruiseControl`, `AutoGasTokSpeed`, `AutoGasCancelSpeed`, `AutoGasSyncSpeed`, `CruiseOnDist` | Automatic cruise activation and accelerator-pedal behavior |

- `AlwaysLateral` permits lateral control even when cruise is not engaged. Tesla's three-finger screen contact toggles it live instead of Experimental Mode; OFF does not disengage steering under active driving control. On supported Tesla vehicles it can also steer at true standstill in a forward-driving gear; moving below the minimum steering speed remains restricted. See [Tesla engagement](tesla.md#engagement-and-standstill).
- Confirmed persistent CAN-controller errors or recurring Casper front-safety-system faults trigger an alert and disable always-on steering too; re-engagement is blocked until the fault clears.
- Always Lateral waits for the first confirmation of valid model, vehicle-parameter, pose, and other required inputs after system startup. Once confirmed, this startup check ends; later input interruptions or disengagement/reengagement do not rearm it. Existing runtime safety handling remains unchanged. Expiry of the startup waiting period alone does not pass this check.
- `AutoEngage`: `0` off, `1` lateral on, `2` lateral on with cruise ready.
- `TeslaAutoTurnSignals`: default OFF, reboot required. On supported Model 3/Y with vehicle CAN and valid physical stalk input, turn lamps start with turn desire, not navigation preparation or distance alone. Measured heading and wheel return govern completion; only confirmed turns can wait at standstill under fresh lateral permission. Automatic lane changes retain preparation-stage lamp confirmation. It does not authorize steering or departure. See [Tesla automatic turn signals](tesla.md#automatic-turn-signals) for prerequisites and closed-course validation.
- `TeslaCanTrafficStop`: independent default-OFF Tesla CAN red-light stopping; restart required. Requires actual openpilot longitudinal control and the exact supported 8-byte vision-backed APP profile, not stock TACC. Below 126 m, confirmed red adds a stop constraint; green releases only its own constraint. Signal failure requests takeover/soft-disable. Other brands ignore it; see [Tesla CAN stopping](tesla.md#can-red-light-stopping) for protocol, pedal override and closed-course validation limits.
- `TeslaManualLaneSignals`, `TeslaModelDesireSignals`, `TeslaModelPathSignals`: independent default-OFF Tesla lamp-only observations; reboot required. All require `TeslaAutoTurnSignals`, `ShareData`, fresh repeated ONNX dashed classification and supported adjacent-lane geometry above 30 km/h. Manual torque/approach can work without cruise; model desire/path predictions require active lateral control and can light early or falsely. Solid/dashed does not prove colour or traffic direction. No steering permission, navigation turn preannouncement or U-turn implementation is added; see the [Tesla guide](tesla.md#optional-lane-change-lamp-observations) for completion, timestamp and physical-validation limits.
- `AutoCruiseControl` covers Hyundai/Kia auto-cruise and soft-hold behavior.
- `TeslaAutoSpeedLimit`: default OFF; full restart required. ON permits automatic speed-wheel adjustment toward the vehicle DAS limit with extension CAN and alpha longitudinal; OFF removes automatic wheel output, not manual scrolling. Previously implicit activation now requires opting in. Adjustment continues during navigation/Carrot speed control; existing navigation slowdown limits still constrain the actual driving target. See [automatic cruise set speed](tesla.md#automatic-cruise-speed).
- `DisableMinSteerSpeed` is vehicle-specific and relates to low-speed steering restrictions on SMDPS-equipped cars.

### Buttons and presets — 16 settings

Select a section title for the code-based state machine, units, and application conditions.

| Section | Parameters | Purpose |
|---|---|---|
| [Button modes](buttons-presets.md#button-modes) | `CruiseButtonMode`, `CancelButtonMode`, `ModeLimiterSync`, `LfaButtonMode`, `PaddleMode` | Cruise, cancel, MODE limiter, LFA, and paddle-button behavior |
| [Speed units](buttons-presets.md#speed-units) | `CruiseSpeedUnit`, `CruiseSpeedUnitBasic`, `CruiseButtonLongDelay` | Short/long-press increments and long-press timing |
| [Button-message tests](buttons-presets.md#button-spam) | `CruiseButtonTest1`, `CruiseButtonTest2`, `CruiseButtonTest3` | Values used to synchronize the stock SCC set speed |
| [Speed presets](buttons-presets.md#speed-presets) | `CruiseSpeed1` through `CruiseSpeed5` | Speed table used by custom mode 3 |

The result depends heavily on whether the car uses stock SCC and which button message the vehicle accepts. Diagnose unexpected behavior with the normal `CruiseButtonMode=0` behavior first.

Volkswagen's separate `SET` button sets current speed and `RES` restores the previous set speed, while `+`/`-` follow the button mode, speed units, and long-press setting. Manual engagement with openpilot longitudinal control remains tied to the physical `SET`/`RES` buttons.

<a id="vehicle-steering"></a>
### Vehicle steering — 67 settings

| Section | Parameters | Purpose |
|---|---|---|
| ONNX Lane and BSD | `ShareData`, `OnnxBsdEnabled`, `OnnxLaneThreshold`, `OnnxLaneIntervalMs`, `OnnxBsdThreshold`, `OnnxBsdSmoothingMs`, `OnnxBsdIntervalMs` | Lane-type detection plus separately controlled camera BSD and tuning |
| Centering | `PathOffset`, `CameraYawTrimDeg` | Path position and camera-yaw trim |
| Steering feel | `SteerActuatorDelay`, `LatSmoothSec`, `LatSuspendAngleDeg`, `CustomSR`, `SteerRatioRate` | Timing, smoothing, suspension angle, and steering ratio |
| [Jetlink phone model](jetlink.md) | `JetlinkJoinDriving` | Whether a ready phone model also takes over while driving straight (default 1) |
| Vehicle > Device hardware | `JetlinkTransport` | Restart after selecting Auto (0), direct USB for Mac/Jetson (1), iOS cable (2) or Off (3). Environment and mode file override this. Direct USB skips NCM, not the HELLO timeout. |
| [Lane change](lane-change.md) and automatic turn | `LaneChangeNeedTorque`, `LaneChangeDelay`, `LaneChangeBsd`, `AtcLaneCount`, `AtcLaneChangeTime`, `AtcTurnPointShift`, `AtcGapSeek`, `LaneLineCheck`, `AutoTurnControl`, `AutoTurnControlRightLaneChange`, `AutoTurnControlSpeedTurn`, `AutoTurnControlTurnEnd`, `UseHiPass`, `VehicleNaviRouteDrive`, `VehicleNaviAtcSeparateSettings`, `VehicleNaviAtcMode`, `VehicleNaviAtcTurnSpeed`, `VehicleNaviAtcHighwaySpeed`, `VehicleNaviAtcTurnEnd`, `VehicleNaviAtcRightLaneChange`, `MapCarHeading`, `NavModelCommand` | Lane-change entry conditions, ATC behavior, and the navigation-model map reference. Right ATC applies `LaneLineCheck` to newly opened lanes on repeat changes after confirming the previous crossing |
| Lane mode | `LatMpcPathCost`, `LatMpcMotionCost`, `LatMpcAccelCost`, `LatMpcJerkCost`, `LatMpcSteeringRateCost`, `LatMpcInputOffset`, `UseLaneLineSpeed`, `UseLaneLineCurveSpeed`, `AdjustLaneOffset`, `LanelessCentering`, `JetlinkLaneChangeBoost`, `PocketLaneHold` | Lane-mode MPC weights and lane-line conditions, laneless lane centring |
| Advanced torque | `LateralTorqueCustom`, `LateralTorqueAccelFactor`, `LateralTorqueFriction`, `LateralTorqueKpV`, `LateralTorqueKiV`, `LateralTorqueKf`, `LateralTorqueKd` | Custom torque-control gains |
| Advanced torque, search only | `NNFF` | Neural-network feedforward for torque steering |
| Steering limits | `CustomSteerMax`, `CustomSteerDeltaUp`, `CustomSteerDeltaDown`, `CustomSteerDeltaUpLC`, `CustomSteerDeltaDownLC` | Maximum torque and torque-rate limits |

`Nav model map car heading` (`MapCarHeading`) defaults to `0`, the original (position on the route, heading along the route 50 m behind and ahead, the whole route). `1` draws the black-and-white route map navigation models such as N16 take at the position on the route, headed along the car's heading, and `2` also draws the route line only from 30 m behind to 260 m ahead with its first 10 m turned onto the car's heading. A device that stored the earlier default `2` is switched to `0` once, at the first start after the update. `Nav model command input` (`NavModelCommand`) defaults to `1`: the next maneuver type and distance (47 floats) are given to the model as originally, and a 0 m arrival after a countdown is held only 20 m / 4 s (35 m / 6 s for left turns and ramps with a map). `0` leaves them out so the route reaches the model through the map only; in replays N16 did not use them as direction and they only shook its plan. `2` gives the NOO input v0 (route shape, current and next guidance, TMAP lane guidance, signal) and is only for models trained on it, not the current N16. Whatever the value, the same vector is logged on `nooInput` at 5 Hz while navigation or the recognizer is alive (to check it against the training data). The log also carries the recognizer stop line, crosswalk and line types, which the model does not get (the phone recognizer answers about once a second; NOO models learn them from the camera). See [the details](carrot-web.md#navigation-map-and-destination-search-navigation).

`ATC lane count` (`AtcLaneCount`) defaults to `0` (off). With `1`, from the standard node-link's lane count of the current road, ATC starts its lane changes for a left or right turn earlier on roads of three or more lanes. The node-link file is downloaded after an update; until then it behaves as the original. See [the conditions](lane-change.md#atclanecount--atc-lane-count).

`ATC turn point shift` (`AtcTurnPointShift`) defaults to `0` (off). With `1`, ATC's turn phase, turn speed and turn end follow where the car turns rather than TMAP's turn point: a left turn's point 10 m earlier, a right turn's 7 m later. `0` keeps TMAP's point. See [the details](lane-change.md#atcturnpointshift--atc-turn-point-shift).

`ATC ease off when blocked` (`AtcGapSeek`) defaults to `0` (off). With `1`, when an ATC lane change toward a turn has waited over 2 s for a car in that side's blind spot, the speed drops 12 km/h so that car passes first. See [the details](lane-change.md#atcgapseek--atc-ease-off-when-blocked).

`Use Hi-Pass` (`UseHiPass`) defaults to `0`. With `1`, ATC does not slow down at tollgates (the speed is left to lead following, curve control and the driver). With `0`, ATC slows to the tollgate's road limit.

`VehicleNaviRouteDrive` is the **vNAVI Route Driving** switch and defaults to off. It enables stock-navigation and CarPlay turn guidance for the route map and ATC. Camera, section-limit and speed-bump control follow their own settings. With `VehicleNaviAtcSeparateSettings` off, stock ATC reuses the Carrot navigation ATC settings (`AutoTurnControl*`); with it on, the dedicated `VehicleNaviAtc*` settings apply. `VehicleNaviAtcHighwaySpeed` sets the ATC turn/fork target on confirmed motorways and expressways (`0` keeps adaptive speed).

`ONNX Lane and BSD Detection` (`ShareData`) runs lane-type classification on the device. Camera BSD is separately controlled by `OnnxBsdEnabled` in the detail screen and defaults to off. When enabled, BSD alternates across configured sides whose model-estimated lane width is at least 2 m; speed and lane-change direction do not gate evaluation. The three-class model distinguishes a blind-spot threat from no nearby vehicle and a distant/rear vehicle. When camera BSD is off, its ONNX network is unloaded while lane classification continues; the visual service and camera subscription remain for lane detection and snapshots. Vehicle-provided BSD is unaffected. The detail screen keeps the feature toggle at the top and shows the BSD detection-area editor in a separate card directly below it, with only side selection, image refresh, point undo/reset, and area save in the primary view. The basic rectangular point picker at the image's upper left uses `1(L)` and `1(R)` labels; tapping empty space adds a point whenever none is selected. Zoom, viewport panning, and whole-area dragging are omitted so only the selected point moves. Two equal-width buttons directly below the four editing actions open the road- and wide-camera images in pop-up dialogs. Runtime state, confidence, performance, diagnostics, and six detail settings open from the lower-right **Expand/Collapse advanced settings** text and are collapsed by default. The editor retains one last camera frame and shows a dim default road example when no frame is available. An area can be saved only after receiving a real camera image in the current session. BSD defaults to off, and saved settings survive a service restart. The update includes OpenCV, prepared automatically during normal startup. When `ShareData` is enabled, the service starts after onroad initialization and model/CAN/Panda readiness have settled for 0.5 seconds. Engaging cruise is not required. It stops offroad and waits again at the next onroad start. See [conditions and detailed values](lane-change.md#sharedata--onnx-lane-and-bsd-detection).

**GPU comparison candidate:** choose `OnnxComputeMode` in settings under **Driving → Steering → ONNX Lane & BSD → ONNX Compute Device**, or with **ONNX compute** on the Carrot Web `/xiaoge/?lang=en` diagnostic page; the choice is kept across reboots and applies at once. Values: 0 is CPU (default), 1 is the GPU FP32 test, and 2 adds same-input CPU inference once per 10 seconds for comparison diagnostics. This selection is persisted separately from the five detection tuning values; select CPU to revert. GPU initialization/execution failure returns to CPU and displays the reason. Models, resolution, thresholds and cadence remain unchanged; device detection equivalence and concurrent driving-model latency still require measurement. See [comparison logs and measurement conditions](lane-change.md#cpu--gpu-comparison-candidate).

**Jetlink tablet:** `OnnxComputeMode` 3 runs the same lane and BSD ONNX models on the Jetlink App's device (for example a Galaxy Tab's Adreno GPU) over the Jetlink USB link, while the driving model keeps its NPU. The comma still prepares each input and decodes the outputs, so thresholds and results are unchanged. It needs a Jetlink App build with auxiliary vision (`carrot_aux_v1`) and an active Jetlink driving session; the first use uploads each model once (about 1 s). Any frame the tablet cannot take — no App, model still loading, tablet hot or busy, a timeout — runs on the comma CPU as in mode 0. The diagnostic page shows the tablet device, round-trip time and fallback count.

**Carrot recognizer (`OnnxCarrotRecognizer`):** with the default `0` (off), enabling `ShareData` runs the default ONNX lane model (`lane.onnx`) and visual BSD (`v_asm`, when `OnnxBsdEnabled` is on) according to `OnnxComputeMode`. Turning on **Driving → Steering → ONNX Lane & BSD → Carrot Recognizer (Jetlink)** (`OnnxCarrotRecognizer = 1`) unloads `lane.onnx` and switches the road camera to the AI Hub Carrot recognizer (`device-inputs/recog.tar.zst.*`, about 110 MB) on the Jetlink App's device. While enabled, frames without the App or refused by the App wait 1 s instead of falling back to `lane.onnx`, and stale results revert to the car's own lane information; visual BSD remains controlled independently by `OnnxBsdEnabled`. The recognizer finds lane colour (white, yellow, blue) and solid/dashed type, crosswalks, stop lines and ten road obstacles (animal, person, bag, work-zone sign, cone, box, rock, pothole, patched pothole, manhole). The next frame goes out as soon as a reply is back, so a fast device runs it on almost every frame and a slow one less often. Lane colour only fills in where the car sends none on CAN and changes after three agreeing results; lane changes towards a yellow line are blocked as before. The `/xiaoge/` diagnostic page draws the results over the road camera image. Needs Jetlink Carrot 0.9.0-carrot.68 or later.

Even when lane mode is enabled through `UseLaneLineSpeed`, control temporarily switches to laneless if the model speed trajectory starts below 70% of measured vehicle speed or ends below 70% of its starting speed. Lane mode can resume after approximately one continuous second of acceptable speeds, provided the existing lane and speed conditions also pass.

`LanelessCentering` (Laneless: lane centring) keeps laneless driving but gently pulls the car toward the lane centre when the model holds to one side. The default `0` is off; `100` uses up to 0.15 m/s² of lateral acceleration on a straight and 0.6 m/s² in a curve, `200` twice that. It immediately corrects the offset between the model path and the lane centre about 2 s ahead, and removes the remaining car offset slowly over a few seconds. It acts only above 30 km/h with both lane lines seen (2.6–4.3 m apart), no lane change, turn, ATC or driver steering, with a model path radius of at least 80 m (50 m when both lines are sure), ramping in over 1 s and out over 0.5 s, and never while lane mode is active. In a curve it pushes out as far as the model holds the inside, but never pushes a car that is already outside the lane centre further out (gone by 0.2 m of offset). How much it removes depends on how hard the model pulls back to its own line, so start at `100` and raise it to `150–200` if the car still sits off centre.

`JetlinkLaneChangeBoost` (Jetlink lane-change boost) defaults to `100` (off). While a phone model (N16, LS2-nav) drives a lane change that is starting, it adds (setting ÷ 100 − 1) times the model's lane-change steering: its curvature minus the road's, taken from the lane lines. `170` makes the lane-change steering 1.7 times as strong. On a Seoul round-trip log the phone models planned only 55–60 % of the internal model's sideways move in the first 2 s, and the driver pushed 10 of 39 changes further (internal model 1 of 15). So `170` is about the internal model, and on the same log the added lateral acceleration stays mostly under 0.2 m/s². It acts only with at least one lane line seen, above 20 km/h and without driver steering. It stays off in curves tighter than a 150 m radius, adds at most 0.6 m/s² of lateral acceleration, and fades at 1.5 m/s² per second when the starting phase ends. It never acts while lane mode is active.

`PocketLaneHold` (keep lane at a pocket) defaults to `0` (off). Where a left-turn pocket opens beside lane 1, the left line bends away, the lane widens and the model heads for the middle of the widened lane, towards the pocket. When the lane ahead is at least 0.5 m wider than the lane driven so far and the right line still runs parallel to its neighbour lane, it steers right only, so the path about 1.5 s ahead passes half the usual width from the right line. `100` adds at most 0.5 m/s² of lateral acceleration. It acts above 30 km/h with both lines and the right neighbour lane seen, no lane change, turn, ATC, blinker or driver steering, and navigation not asking for the left or a U-turn; it starts after 0.3 s and changes at 1 m/s² per second. It stays off in curves tighter than a 150 m radius and while lane mode is active. On a Seoul round-trip log it acted 8 times in 193 minutes, at all 6 places where the driver pulled the wheel right, at least 1 s earlier.

A larger `SteerActuatorDelay` compensates by commanding earlier. A larger `LatSmoothSec` is smoother but may respond more slowly. Changing both together makes diagnosis difficult.

`CenterToFrontRatio` is the **center of gravity ratio for all brands**. `0` uses the vehicle default; `31–69%` selects a ratio. Changes apply smoothly without restarting. Defaults: Hyundai/Kia/Genesis `40%`, Toyota/Lexus `44%`, Mazda `41%`, Volkswagen `45%`; Honda varies by model. Compare a small increase for late entry or a decrease for cutting inside; effects depend on lane mode and vehicle. Keep SAD and SR unchanged. Revert to the previous value or `0` if worse. Actual wheelbase stays unchanged; the input range is not a road-validated range.

The default `SteerRatioRate` of `100%` applies the learned steering ratio without scaling. It is used when `CustomSR=0`; a stored rate outside the allowed range (`30–200%`) safely falls back to `100%`.

Manual steering ratio and learned-ratio scaling also apply to VW MEB, including ID.4. `CustomSR=159` selects a ratio of `15.9` and takes precedence over learned-ratio scaling. `CustomSR=0` with `SteerRatioRate=100%` uses the learned ratio unchanged; the control loop rereads settings while running. Selecting a manual ratio does not stop learning; it selects the value used for control.

Previously ignored ID.4 values now take effect. For example, with `CustomSR=0`, a saved rate of `30%` applies `0.3 times` the learned ratio. Set the rate to `100%` to use the learned value unchanged.

`LateralTorqueCustom` and `CustomSteer*` are advanced settings that can affect the vehicle tune and safety limits. Do not alter them without a vehicle-specific validated baseline and a recovery path.

#### NNFF torque control

`NNFF` is a neural-network feedforward option that defaults to off. Enabling selects torque-controller tuning on vehicles without angle control and uses NNFF when a matching model is available. Vehicles supported by comma's own NNFF retain that path's precedence; angle-control vehicles are unaffected.

Disabling turns off this NNFF option without changing the separate `NNFFLite` value. Changes apply at the next onroad start or after a device reboot, rather than immediately during a drive. An absent startup notice alone does not establish whether NNFF is active.

#### Steering recovery after driver intervention

Hyundai/Kia/Genesis angle-control vehicles use the former combined mode 3 as standard. The mode selector has been removed, and previously saved mode values are ignored. Torque-control vehicles are unaffected.

- Steering-error and driver-force levels and trends permit limited recovery as they converge. Unclear convergence pauses the increase or gently reduces it.
- A rapid force decline after sustained intervention takes priority. Once low force is confirmed, smaller error permits faster torque-ceiling recovery and larger error slows it. The two recovery increases are never added together.
- Strong renewed intervention yields quickly. While the ceiling recovers, a hand that pushes against the command with more than 60% of the press threshold (`steeringPressed`) takes it just as quickly, but only for as long as it pushes; a tug of up to 0.025 seconds takes nothing. What the hand took then comes back at 90 per second (the maximum is 250). Once a force in either direction was over those 60% during a recovery, it ends only after 2 seconds without one; until then such a hand still gets the ceiling. A single sample of force used to drop the ceiling to the minimum, and it needed about 2 seconds to come back. Target steering angles and existing angle limits remain unchanged.

Force-sensor trends do not establish loss of hand contact or driver consent to handover. Existing `steeringPressed` and driver monitoring remain unchanged. Making this behavior standard does not establish the same steering feel on every vehicle.

### Speed and deceleration

| Section | Parameters | Purpose |
|---|---|---|
| [Speed cameras](speed-deceleration.md#speed-camera) | `AutoNaviSpeedCtrlMode`, `AutoNaviSpeedCtrlEnd`, `VehicleNaviSpeedCtrlEnd`, `AutoNaviRearCameraHoldDistance`, `AutoNaviSpeedDecelRate`, `AutoNaviSpeedSafetyFactor`, `AutoNaviCountDownMode`, `VehicleNaviCanControl`, `VehicleNaviSchoolZoneControl`, `VehicleNaviDecelCancel`(`VehicleNaviDecelCancelBox`, `VehicleNaviDecelCancelMobileZone`, `VehicleNaviDecelCancelBump`, `VehicleNaviDecelCancelUnknown`, `VehicleNaviDecelCancelEarlyWarning`), `VehicleNaviSectionAvgControl`, `VehicleSpeedCameraControlMode`, `VehicleSpeedCameraDistanceTime` | Event types, rear-camera post-pass hold, stock camera distance matching and virtual distance, EV4 camera/bump support and average-speed validation status, PV5 warning-confirmed camera retention/cancellation and section speed caps, deceleration start, and target speed |
| [Road speed limit](speed-deceleration.md#road-speed-limit) | `AutoRoadSpeedLimitOffset`, `AutoRoadSpeedAdjust`, `AutoSpeedUptoRoadSpeedLimit` | Desired-speed adjustment from the road limit |
| [Speed bumps](speed-deceleration.md#speed-bump) | `AutoNaviSpeedBumpTime`, `AutoNaviSpeedBumpSpeed`, `AutoNaviSpeedBumpEndDistance`, `AutoNaviSpeedBumpShakeRelease` | Completion time, crossing speed, early-release distance, and release once the car has shaken over the bump |
| [Curves and turns](speed-deceleration.md#curve-turn) | `AutoCurveSpeedFactor`, `AutoCurveSpeedLowerLimit`, `AutoCurveSpeedTurnLowerLimit`, `TurnSpeedControlMode`, `MapTurnSpeedFactor`, `ApplyModelSpeed` | Curve slowing from curvature and distance, prompt recovery after confirmed easing, and route-turn speed |
| [Stock navigation curves and junctions](#vehicle-navi-curve) | `VehicleNaviCurveControl`, `VehicleNaviCurveMppControl`, `VehicleNaviRampCurveControl`, `VehicleNaviCurveSpeedFactor`, `VehicleNaviCurveCtrlEnd`, `VehicleNaviJunctionAssist` | Curve slowing from the CAN FD stock navigation curvature, exit-ramp curves, and an acceleration cap before forks and merges (trial, off by default) |
| [Traffic lights](speed-deceleration.md#traffic-light) | `TrafficLightDetectMode`, `ModelVSignalDecel`, `TrafficStopDistanceAdjust`, `TrafficStopGap` | Stop/go detection, stop-position adjustment, and automatic stopped-vehicle alignment |

`AutoNaviSpeedCtrlMode` is `0` off, `1` fixed speed cameras, `2` cameras plus speed bumps, or `3` those events plus mobile-camera events.

In Speed cameras, set separate completion times of 3–20 seconds for external apps (`AutoNaviSpeedCtrlEnd`) and stock navigation (`VehicleNaviSpeedCtrlEnd`). Active external safety alerts take priority. When none applies and stock camera control is eligible, the stock time applies even while the app continues to provide route guidance.

`VehicleSpeedCameraControlMode=2` treats a new accelerator press after vehicle-received camera deceleration has actually begun as a request to ignore the current event. It keeps the highest speed reached while accelerating as the floor until the event ends; an accelerator held from before deceleration began does not start the override.

`AutoNaviSpeedDecelRate` defaults to `120` (1.20 m/s²); a lower value begins slowing farther away. Updating the software does not change an existing saved value. `AutoNaviSpeedSafetyFactor` applies a percentage of the event limit as the target. Before tuning either value, confirm that the event type, limit, and remaining distance are being received correctly.

`TrafficLightDetectMode` is `0` off, `1` stop detection, or `2` stop and go detection. This is model-based assistance; the driver must always verify the signal.

<a id="vehicle-navi-curve"></a>
`VehicleNaviCurveControl` (stock navigation curve slowing) slows before curves from the route curvature that the CAN FD stock navigation sends (0x094/0x4BA·0x4B7, ramps 0x098/0x4B0, forks 0x09A/0x4BF) when no external navigation is connected. The default `0` is off. It acts only on stock link classes motorway, IC or JC (1–3); the target speed is the external-navigation curve-table speed for the curve radius × `VehicleNaviCurveSpeedFactor` (default 100%, 50–300%), never below `AutoCurveSpeedLowerLimit`, and it holds until the end of the curve. `VehicleNaviCurveCtrlEnd` (default 3 s) is how many seconds before the curve point slowing must be done. `VehicleNaviCurveMppControl` (default on) also slows without route guidance (most probable path), and `VehicleNaviRampCurveControl` (default on) adds the exit-ramp curves when the stock turn-by-turn guidance points to that exit, or when only the blinker toward an exit within 600 m is on and the guidance points nowhere else; the ramp curves stay for 6 s and across the route reset after taking the exit. `VehicleNaviJunctionAssist` (default off) caps acceleration at 0.8 m/s² within 300 m of a fork or merge above 36 km/h while the accelerator is not pressed. Neither acts while external navigation is connected, and a curve route reset does not affect speed-camera or bump events. Trial feature, not yet verified on a car.

### Cruise and following gap — 36 settings

| Section | Parameters | Purpose |
|---|---|---|
| [Driving mode](cruise-gap.md#driving-mode) | `MyDrivingMode`, `MyDrivingModeAuto` | Eco, safe, normal, high-speed modes and automatic selection |
| [Speed-based acceleration](cruise-gap.md#acceleration-table) | `CruiseMaxVals0` through `CruiseMaxVals6` | Maximum acceleration tendency by speed band |
| [Stopping and restarting](cruise-gap.md#stop-resume) | `StopDistanceCarrot`, `StoppingAccel`, `VEgoStopping`, `AChangeCostStarting` | Stop position, stop entry, and restart behavior |
| [Longitudinal tuning](cruise-gap.md#longitudinal-tuning) | `LongTuningKpV`, `LongTuningKiV`, `LongTuningKf`, `LongActuatorDelay` | Ray EV Comma Pedal applies saved gains; other Hyundai/Kia/Genesis fix/hide `100/0/100`; Toyota/Lexus fix/hide `0/0/100`; VW MEB, including ID.4, applies saved gains |
| [Following gap](cruise-gap.md#following-gap) | `TFollowGap1` through `TFollowGap4`, `DynamicTFollowLC`, `SpeedTFFactor`, `TFollowDecelBoost` | Gap times, lane-change relief using selected leads, and deceleration margin (default 0%) |
| [Following responsiveness](cruise-gap.md#lead-response) | `LeadAccelResponse`, `LeadAccelResponseTF1`–`LeadAccelResponseTF4` | Lead-start, acceleration and approach response at every following-distance level |
| [Carrot cruise](cruise-gap.md#carrot-cruise) | `CruiseEcoControl`, `CruiseCoastingPercent`, `CarrotCruiseMode`, `ParallaxLaneAssist`, `CarrotCruiseDecel`, `CarrotCruiseAtcDecel` | Economy control, coasting margin with a fixed entry reference (default 0%: existing control), and cruise deceleration limits. Standard steering during lane changes or driver input in modes 2 and 3 |

[Carrot Cruise Mode](cruise-gap.md#carrot-cruise) 0 keeps standard control. In mode 3, set [LFA Button Mode](buttons-presets.md#button-modes) to 2, then tap and release LFA. Gray **Carrot** on comma four means standby. Engage regular cruise separately. With CarrotPilot controlling speed, the label turns green when Parallax assists, for example on approach to a signal stop or a guided turn.

With NOO v8 in mode 3, both models and radar can agree to assist with slowing behind a moving lead during gray standby. There is no separate switch. V4.4.7 highway lane centering requires eligible Parallax steering. Mode 1 and deceleration-only sections exclude it. Review the version and cautions in the [model dialog](carrot-web.md).

`MyDrivingMode` is `1` eco, `2` safe, `3` normal, or `4` high speed. High-speed mode ignores traffic-light control and increases acceleration tendency, so read its behavior before selecting it.

Eco caps lead response at 2. Safe, Normal and High retain the selected value. Caps follow common/gap-specific selection and never raise lower choices or 0. Eco ×1.1 and Safe ×1.2 TF multipliers remain, with gradual release of mode allowance. Automatic selection uses Safe for stopping approaches and sustained slow following. Outside a stopping approach, lead acceleration above 1.0 m/s² for about 0.5 seconds restores Normal/Eco; otherwise, it requires three seconds of flow recovery or four seconds with no lead at 15 km/h or above.

`CruiseGapLevels` (Gap cycle levels) limits button cycling to 2 through the vehicle-supported maximum, which is the default. 2 uses TF1 and TF2; 3 uses TF1 through TF3. It applies on the next gap-button press and preserves unused TF and following responsiveness values. Applies with openpilot longitudinal control.

`TFollowGap1` through `TFollowGap4` are stored in hundredths of a second. Lower values reduce the time gap. Use `LeadAccelResponse` for acceleration response: levels 1–3 are gradual, 4 is quick, and 5 retains maximum response. Braking-onset distance is not separately remembered to enlarge the gap.

`LeadAccelResponse`: Adjusts how the car follows a lead vehicle as it starts or speeds up. Lower levels close the gap more gradually; higher levels follow more quickly. Level 0 turns off the acceleration boost, and level 5 is the most responsive test setting. See [Following responsiveness](cruise-gap.md#lead-response) for details. Extra-headroom hold conditions apply up to 1.2 times TF distance (speed × TF + stopping distance), ease progressively from 1.2 to 1.5 times, and no longer pause recovery at or above 1.5 times regardless of lead speed.

`SpeedTFFactor` applies a linear speed multiplier to the selected base TF: 10 is unchanged; 20 doubles it at 100 km/h. `LeadAccelResponseTF1`–`TF4` use the common response at -1 and a gap-specific response at 0–5. Levels 4–5 retain speed TF. The driving-screen bar shows the dynamically adjusted following target in metres.

Deceleration preview operates independently of the response level. During active control, remaining correction releases progressively when relative acceleration eases or the lead switches between radar and vision or disappears. Accelerator or brake intervention and longitudinal control exit clear it immediately.

`LongTuning*` and `LongActuatorDelay` are advanced settings that directly affect vehicles using openpilot longitudinal control. Identified Ray EV Comma Pedal configurations expose these gains and apply saved values to speed PID. Other Hyundai, Kia, and Genesis configurations fix `LongTuningKpV`, `LongTuningKiV`, and `LongTuningKf` at the safe `100/0/100` values and hide them from settings. Toyota/Lexus fix and hide common gains at `0/0/100` to avoid duplicate correction before their dedicated controller. Some parameters have no effect when stock ACC remains responsible for acceleration and braking.

<a id="stop-go-assist"></a>
`StopGoLongAssist` (stop & go longitudinal assist) defaults to `0` (off). `1` adds up to 0.3 s of following time when closing on a slower lead inside the gap (up to 45 km/h, fading out by 65 km/h), strengthens weak braking behind a stopped lead below 3 m/s to fit the stop distance (down to -1.5 m/s²), and on CAN FD cars requests -0.5 m/s² braking if the car moves again after a stop that SCC has not confirmed as held. `2` also starts at once, without waiting for the stop distance, when a radar lead pulls away within 3 s of standstill (more than 0.3 m/s faster, 0.1 m/s² accelerating and 2.5 m away), up to 1.2 m/s²; it never does so during a signal stop, red light or E2E stop. `3` also eases the deceleration below 2 m/s behind a stopped lead, so the car may stop a little closer (at least 2.5 m from the lead). `StopGoStopStrength` and `StopGoStartStrength` (0–10, default 5 = the values above) scale the stop assist (0.06–0.6 s extra gap, braking floor -0.7 to -2.5 m/s²) and the departure assist (0.4–2.2 m/s², within the planner acceleration cap); `0` turns that part off. It does not act with the accelerator or brake pressed, during soft hold or a lane change. Trial feature, not yet verified on a car. The three settings are under Cruise & Speed in this branch's own [Joongyu Lab](#joongyu-lab) menu.

<a id="virtual-shift"></a>
`VirtualShiftTest` (virtual gear shift mode) is a test feature and defaults to `0` (off). It works only on CAN-FD cars with camera SCC and openpilot longitudinal control whose regen paddles are on `0x1CF`; set regen to i-PEDAL. With `1`, holding both regen paddles for 0.5 s starts the engine mode, and holding them again ends it. It starts in D (automatic): the virtual gear follows the speed and the pedal, and the C4 screen shows `D1`, `D2` and so on. Tapping both paddles changes between D and manual. The right paddle shifts up and the left one down. In D a single paddle makes it manual for a while: 10 s after the last shift, or when the car stops, D is back. The mode starts in any gear and stays on when the lever moves. In P and N the accelerator pedal revs the idling engine, sound included, up to the redline. In D and R the same pedal moves the car, so check the letter on the screen (`P` or `N`) first. The ratios are those of the Avante N 8-speed wet DCT unless you change them. In the engine mode the C4 driving screen shows an engine speed bar, the gear (`P`, `R` or `N` out of D) and the speed in place of the status line and the speed column, with alerts on top (C3 and C3X screens do not change). With the cruise off only the screen and the sound change, and the speed limiter at the redline described below. With the cruise on the car never accelerates by itself, as in [Carrot Cruise](cruise-gap.md#carrot-cruise), and with the foot off it slows by 0.2-1.5 m/s² in proportion to the virtual engine speed; it still brakes harder for a car ahead or a light when it has to. On a paddle shift the comma interrupts the cruise signal while the paddle is down and 0.1 s on (0.3 s after more than 0.3 s), so the car falls back to its own regen for a moment and jerks. While openpilot itself has to slow by 0.5 m/s² or more (once it does, until that is under 0.3 m/s²), or warns of a collision, the paddles only change the virtual gear and the braking goes on; with shift mode `1` a downshift above 20 km/h then brakes 1.2 m/s² harder for 0.2 s instead (not beyond 3 m/s² in all; harder braking than that stays as it is). When that begins while a paddle is down, the braking comes back at once. `VirtualShiftFeel` picks how a shift is felt. When pulling away in first gear the revs rise with the pedal before the car does, like a slipping clutch, until the wheels have caught up. In the engine mode the paddles only shift the virtual gears. Panda tells the car that they are not pressed, so the car keeps its regen level and does not slow harder when the left paddle is held; use the brake for that. Set the regen level before starting the engine mode. While this setting is on Panda also takes the paddle warning in the cluster back at once, though it may rarely show for a moment. After the setting is first switched on this starts with the next ignition. At 6,700 rpm with the accelerator pressed the needle stops. Until the engine is below 6,500 rpm, shifts up or the foot is off, the comma interrupts the cruise signal (from 6,200 rpm with the pedal more than half down) and switches on the car's own speed limiter (MSLA) at that speed, so that the car gets no faster; afterwards it switches it off again. It is the same signal as holding down the driving-assist button on the wheel, so the cluster shows the limit. It is not used below 32 km/h. Pressing the pedal deep enough for the car to give way overrides the limit. This is on test: how fast the force goes is not known yet. If the limit stays on, hold down the driving-assist button to switch it off. When a brake ends the cruise in the engine mode, it comes back by itself once the brake is released in D at 20 km/h or more. After the cancel button it stays off. In the engine mode the chimes and the HDP text in the cluster for the cruise going on and off are left out; warnings still sound. Ending the engine mode sets the cruise speed to the present speed. Switching the setting off ends it too, and it is always off after start-up. While this setting is on, [PaddleShift Mode](buttons-presets.md#button-modes) answers a single paddle 0.2 s later. While the engine mode is on, driver monitoring and the eyes on the C4 are off and return when it ends. That also holds while openpilot steers: no attention alert comes, so watching the road is up to you.

`VirtualShiftFeel` (shift mode) picks how a shift is felt. It defaults to `1` and changes at once, also while driving. `1` interrupts the cruise signal for 0.2 s at every upshift of D. `2` asks for 1.5 m/s² more than the car does (at most 2.0 m/s²) for 0.2 s on an upshift with the pedal pressed, and brakes 1.2 m/s² harder for 0.2 s on a paddle downshift with the foot off, unless openpilot itself has to brake just then. Whether the car accepts more acceleration than the pedal asks for is not confirmed yet. The push ends at once when the foot lifts or brakes, and with a close lead or above 100 km/h. `3` vibrates the steering wheel for 0.15 s on a shift, and on and off at the redline. That is the vibration of the lane departure warning, so the two can be confused, and it may not be felt if the car's haptic warnings are off. `1` and `2` are felt only with the cruise on, `3` also without it.

`VirtualShiftRange` sets the revs that D uses: `0` eco (1,050-4,500 rpm), `1` normal (1,200-6,000 rpm, the default), `2` sport (1,800-6,600 rpm). With a light foot it shifts up at low revs, and the deeper the pedal, the higher they go (eco: about 1,860 rpm at 30%, 2,330 rpm at 50%, 4,500 rpm at full pedal). Holding the gap button in the engine mode steps through them and leaves Carrot's driving mode alone. `VirtualShiftGears` holds the ratios of gears 1 to 8 and two final drives (one for gears 1, 2, 5 and 6, one for 3, 4, 7 and 8), separated by commas. Use `0` for gears the car does not have, and the same number twice for a single final drive. Empty, or ratios that do not get smaller with every gear, means the Avante N. `VirtualShiftTone` holds the exhaust pops, the bass and the roughness of the engine sound, each 0 to 100, `50,50,50` by default. It pops only when you lift off after a hard pull at high revs, softly in normal and never in eco. All three are changed in Carrot Web > Tools > Virtual gear shift.

The engine sound (`VirtualShiftSound`), where it plays (`VirtualShiftOutput`) and the car to connect (`CarAudioAddress`) are chosen in [Carrot Web Tools](carrot-web.md#virtual-shift), not in the settings menu.

`StoppingAccel` is adjustable again: default `-50`, range `-100 to -50`, step `10`. The stored value is multiplied by 0.01, with the same bounds enforced by control. Original stop-entry and braking behavior and vehicle-specific soft hold are restored; changes apply within about one second. See [Stopping and restarting](cruise-gap.md#stop-resume).

`VEgoStopping` has a range of `10–100` and a default of `50`; `10` means `0.10 m/s`. Previously stored values below `10` are automatically raised to `10`, and control enforces the same minimum during driving.

For Hyundai/Kia CANFD openpilot longitudinal control, aReqRaw and aReqValue become zero in the first StopReq frame, so this setting does not change transmitted acceleration while StopReq remains active. Automatic release/retry is removed.

## Vehicle and hardware

Vehicle and hardware has 26 general menu settings and 1 search-only driver-monitoring exception. These settings describe the car, harness, and device hardware configuration. Do not enable them merely as a display experiment.

| Group | Parameters | Purpose |
|---|---|---|
| Hyundai/Kia | `HyundaiCameraSCC`, `IsLdwsCar`, `HapticFeedbackWhenSpeedCamera`, `NaviLimitDisplay` | SCC connection, LDWS behavior and the cluster AUTO green display (speed-camera haptics have no effect at present) |
| CAN FD/HDA | `CanfdHDA2`, `HyundaiCanfdClusterDirectTx`, `CanfdDebug`, `HDPuse`, `CcncClusterDisplay` | HDA2 selection, cluster direct send, CAN FD diagnostics, HDP, and CCNC cluster display options |
| Radar | `EnableRadarTracks`, `RadarTrackFlip`, `EnableCornerRadar`, `CarrotRadarMode`, `CarrotRadarCutInSensitivity` | SCC/front radar (including supported Bosch passive reception), front-track orientation, corner radar, and Carrot Radar processing and cut-in sensitivity |
| Driver monitoring | `DriverMonitoringEnabled` (search only), `DriverMonitoringMode`, `CarrotVisionEnabled`, `MuteDoor`, `MuteSeatbelt` | Driver monitoring and selected vehicle alerts |
| Vehicle assistance | `MaxAngleFrames`, `SpeedFromPCM` | Steering-angle frames and stock-SCC speed control |
| Device hardware | `CommaPedalEnabled`, `HardwareC3xLite`, `JetlinkTransport` | Comma Pedal permission for vehicles without ACC, C3X Lite hardware configuration, and the external compute link |

`CanfdBvmView` (cluster blind-spot camera) sends 0x400 (SVM_STATUS) at the stock 5 Hz on CAN FD cars to show a side camera in the cluster. Each frame goes out right behind the car's own 0x400, so that the two do not collide on the bus; where the car sends none it keeps its own 5 Hz. `0` off (default, back to `0` after a reboot), `1` left, `2` right, `3` the stock view value 7, `4` alternate sides (`CanfdBvmAltTime`, 0.1 s units, default 1.0 s, at least 0.2 s), `11–16` send the stock values 1–6 as-is (1–3 left, 4–6 right). `CanfdBvmReverse` shows `1` left or `2` right first while in reverse. Panda passes only the values 1–7, and nothing is sent on an HDA2 harness where ECAN is bus 1. Some cars have a stock SVM sending the same ID, so set it back to `0` if the cluster shows anything odd or warns. The panda safety code changed, so the panda firmware is updated after this update. The three settings are under [CAN-FD] Blind-Spot Camera in this branch's own [Joongyu Lab](#joongyu-lab) menu.

> [!CAUTION]
> Incorrect `HyundaiCameraSCC`, `CanfdHDA2`, `EnableRadarTracks`, `CarrotRadarMode`, `CarrotRadarCutInSensitivity`, or `SpeedFromPCM` values can change vehicle identification, SCC, radar, or longitudinal behavior. Confirm the vehicle, model year, HDA generation, harness location, and whether stock ACC is retained.

`NaviLimitDisplay` defaults to off. Restart after changing it. On compatible classic CAN Hyundai/Kia vehicles with camera SCC and openpilot longitudinal control, the option applies while the stock cluster shows `AUTO`. When the selected and displayed speeds match the stock navigation limit, both `AUTO` and the digits turn green. During camera slowdown, only `AUTO` turns green. While the set speed matches the limit, the green display stays on without the camera blink; other blinking and driver alerts are unchanged.

The display requires a 4-byte `LFAHDA_MFC` and compatible 8-byte `SCC11` and `Navi_HU` messages. CAN-FD and mph clusters are excluded. The previous display returns when stock AUTO is off or data expires. Acceleration, braking and steering are unchanged.

`DriverMonitoringEnabled` defaults to ON and is available only through Carrot Web setting search. Search for the parameter name to find it. The OFF option is intended for an absent or failed DM camera; leaving the default ON unchanged is recommended. Turning it off stops normal-driving driver-monitoring alerts, monitoring-triggered force deceleration, and lockout, and may violate applicable laws or driving requirements depending on where and how the vehicle is used. Driver View keeps face preview with neutral enforcement. A Web OFF persists across drives and restarts until you manually turn the setting back ON. File and QR backups, restores and setting profiles exclude this value, so a backup from another device cannot turn monitoring off.

Regardless of gear or speed, including at standstill, three distinct physical CANCEL presses within 0.5 seconds on Hyundai, Kia and Genesis or three seconds on other brands turn monitoring off for the current ignition session without changing `DriverMonitoringEnabled`. Gear and speed changes do not reset the count. Automatic-control CANCEL echoes and BT CANCEL do not count. Any received non-CANCEL vehicle-button event, whether a press or release, resets the sequence. Invalid or stale state, an input-stream gap, or timeout also resets it; an indistinguishable stock-ACC speed-button echo may reset progress too. The next ignition-on or manager/device restart clears only the temporary off state, so monitoring resumes only if the saved setting is ON. `DriverMonitoringMode` and `CarrotVisionEnabled` remain unchanged.

`DriverMonitoringMode` applies while driver monitoring is on. It defaults to 0: stock comma camera monitoring criteria, or 15/30/45-second interaction monitoring when the camera is absent or failed. Mode 1 is for controlled experiments, with empty-road timing extensions and an interaction grace before camera warnings. Modes 2 and 3 are only for testing work-PDA environments such as police or government vehicles: on top of mode 1, 2 turns off the phone-use check and 3 turns off the phone-use and head-pose checks (eye-closure and drowsiness monitoring stay on). General users must not use them; use only in controlled test conditions on public roads. A shared exception resets the usage restriction after one continuous second of valid Park, standstill and disengaged status. Mode changes apply live at roughly half-second intervals without rebooting. Switching preserves accumulated monitoring time, warning counts and lockout, and ends the previous interaction grace and forward-attention streak. See [driver monitoring and experimental-use conditions](driver-monitoring.md). `CarrotVisionEnabled` controls web road video independently. `DisableDM` remains migration-only; only its old value 2 video function is migrated once to `CarrotVisionEnabled`. Validated original `STEER_TOUCH_2AF` input on Hyundai/Kia/Genesis CAN-FD is supported without a vehicle-name whitelist, with held-contact and new-contact behavior depending on camera availability and mode.

See [Radar tracks and corner radar](radar.md) before changing radar modes.

**Cluster CAN Direct Send** (`HyundaiCanfdClusterDirectTx`) compares the original direct-send method on Hyundai/Kia/Genesis CAN-FD CameraSCC vehicles with intermittent cluster warnings. It defaults to OFF for every vehicle; enable it manually on an affected vehicle. Reboot the device after changing it. Updated Panda firmware supporting this setting is required. Resolution of vehicle warnings has not been validated.

### Indicator Control

Manual lane-change detection retains an established approach when valid width returns within 0.15s of the last valid observation. The output stage uses the detector’s lane-admission decision. [Detailed behavior](lane-change.md)

Settings > Vehicle & Hardware > Indicator Control > Output Device contains `ClassicCgwBlinker` and `ClassicCgwBlinkerTest` for classic-CAN Hyundai/Kia cars. Automatic indication (`AutoBlinkerControl`, `ManualLaneChangeIndicator`, `ManualTurnIndicator`, `ModelDesireIndicator`, `ModelPathIndicator`), the Kick (`CanfdBlinkerKick` and its details), lever behavior (`BlinkerLatchedTurn`, `LeverTurnIntent`, `LaneChangeLeverWait`) and the lane-change holds (`TunnelLaneChangeHold`, `RoundaboutLaneChangeHold`) are under Turnlight Settings in this branch's own [Joongyu Lab](#joongyu-lab) menu.

**Turnlight auto** (`CanfdBlinkerKick`): when you steer across a lane line (not a yellow one) without the blinker, it flashes that side's blinker for about 1 s (in D). With `CanfdBlinkerKickModelMode` other than 1 it also flashes when a remote, app, voice or navigation lane change starts, and on a CAN-FD car it stays on from the announcement of a navigation left/right turn (about 43-60 m before) until the turn is done (steering control in use; kept through a red light; the lever, CANCEL or leaving D ends it for that turn). It stays off while a blinker is already on, during a tunnel or roundabout lane-change hold, while the cruise CANCEL latch is set, while the lever is worked and with a trailer. The lamp reads back like the driver's own blinker (as on joongyu01/carrot-wip-dev), which is why it stays short. It runs on camera-SCC CAN-FD cars with ECAN SPAS 0x165 (24 bytes), 0x16A (32 bytes) and stalk 0x3C1 or 0x417 (8 bytes each).

Panda/SPAS also supports the ECAN 0x417 (8-byte) lever input identified in Carnival logs. It selects one observed lever protocol at startup, preferring 0x3C1 when both are present. The selected input must have a valid checksum, fresh reception and an established neutral state; lamp status 0x413 is not a substitute for driver input. Restart after updating and verify physical indication on the vehicle.

`CanfdBlinkerKickMode` selects ECU-acknowledged transmission with 0 or the existing stock-frame piggyback fallback with 1. 2 and 3 send directly at 25 Hz and 100 Hz when the ECU does not answer, without waiting for the stock frame. They need Panda firmware built with direct sending (otherwise they go out like 1, and 2 drops to 25 Hz), can cause CAN errors, and direct sending applies from the next onroad start. Enabling applies on the next onroad start and requires updated Panda firmware. Disabling applies immediately. Enabling Kick suspends USB2CAN/BT2CAN output. It disables `CanfdBlinkerControl` on the next onroad start.

Unless `CanfdBlinkerSpas2Only` is 1, 3 or 4 (the parking ECU stays on and SPAS2 goes out at once, without asking), every request asks the parking ECU and waits 0.4 s for a reply. Without one, mode 1 sends behind the stock frames, and an earlier unanswered probe never skips the next one. An ECU that refuses the quiet request (7F 28) is also waited out for the full 0.4 s, then SPAS2 alone goes behind its stock frames. Mode 0 always needs an ECU reply.

Saved output and common indication settings are retained. `AutoBlinkerControl=0` disables automatic indication, so select the desired common features. Explicit Bluetooth indicator buttons produce a single tap in D. The independent hold/3/5/7-flash `CanfdBlinkerKickModelMode` setting is retired. Residual physical flashing after a SPAS request ends depends on the vehicle.

A valid explicit Bluetooth indicator tap enters ordinary lane-change admission once its matching physical lamp is on. Starting requires at least 30 km/h, active lateral control and the existing lane, blind-spot and steering-confirmation conditions. Model observation and automatic manual-turn indications do not become lane-change requests. Residual flashes after the request ends or the remote disconnects cannot start a new lane change.

With Panda/SPAS, a BT tap normally ends after three observed lamp on/off cycles. A same-direction lane change started by that request keeps its indicator through starting and finishing; an early completion still finishes three flashes. Lever input, invalid inputs and remote disconnection take priority; losing lateral control, cancellation or opposite steering during the change ends the output immediately. Missing or stuck lamp phase is bounded to four seconds, and a continuing lane-change state to fifteen seconds. Extending indication does not create a new lane-change request.

For manual lane changes and manual turns, Panda/SPAS delays normal completion until two seconds after the first transmission request. While transmission is preparing, normal completion can wait up to two seconds from observation start. Physical lever input, cruise cancellation, disabling the feature, opposite lamps and input or lane errors end the request immediately. Actual flash count requires vehicle verification.

On a car with a lever message the Kick lamp is not isolated: it reads back like the driver's blinker, so it stays about 1 s. The no-lever and no-stock test modes keep the own-lamp record and lamp isolation.

**Allow cars without a lever message (test)** (`CanfdBlinkerKickNoLever`) is a default-off test feature used together with `CanfdBlinkerKick`. From the next onroad start it enables the Kick only on camera-SCC CAN-FD cars whose ECAN has the stock SPAS `0x165` (24 bytes) and `0x16A` (32 bytes) but no `0x3C1` lever message (for example the Tucson HDA1). Cars with a `0x3C1` lever keep the existing conditions. Without a lever to check, it sends only after the own-lamp record and lamp isolation are confirmed, and stops at once when the hazards or the opposite lamp come on. A lever operation toward the same side cannot be told apart. The Panda firmware does not change. Check the lamp parked with a Bluetooth indicator button first, then test while driving.

**Allow cars without stock SPAS (test)** (`CanfdBlinkerKickNoStock`) is a default-off test feature used together with `CanfdBlinkerKick`. From the next onroad start it enables the Kick on camera-SCC CAN-FD cars whose ECAN has no stock SPAS `0x165`/`0x16A` at all (no parking ECU, for example the Niro Hybrid 2nd gen); turning it on switches `CanfdBlinkerControl` off. It sends directly at 50 Hz only while no stock SPAS is seen and ends every session with 0.3 s of direction 0. It checks the own-lamp record and lamp isolation instead of a lever signal. The Panda firmware does not change.

**Panda/SPAS indicator P test** (`CanfdBlinkerKickTest`): with the Kick on (after a restart), in P, not engaged and with the indicators off, `1` sends left and `2` right for 3 s through the same path as while driving, then it returns to `0`. A car with a lever needs it in neutral. If the exterior lamps flash, automatic indication while driving uses the same path. With `CanfdBlinkerKickMode` `0` nothing is sent on a car whose parking ECU does not answer; keep it at `1`. Hazards or leaving P stop it at once.

**Classic CAN indicator output (CGW1, test)** (`ClassicCgwBlinker`) is a default-off test feature for classic-CAN Hyundai/Kia only. When it is on, from the next onroad start Panda admits this output only on a classic-CAN car with the stock 8-byte CGW1 (`0x541`) on bus 0 and no pedal interceptor. CAN-FD cars and cars without the switch keep the previous Panda behavior. It sends the stock CGW1 frame with only the lever side and that side's lamp bit changed, flashing every 0.35 s, right behind the stock frame. Automatic indication follows `AutoBlinkerControl` and the other common settings (1: ATC turns, 2: turns and navigation lane changes). A real lever or hazard switch stops the output at once, and turning it off applies immediately. One request runs for about 30 s at most; a longer one pauses for 1 s and continues.

Results differ by car. With the same method the Palisade lit its exterior lamps and the K5 DL3 only its cluster and blind-spot display. Start with the **Classic CAN indicator P test** (`ClassicCgwBlinkerTest`): in P, not engaged, stock indicators off, it sends for 3 s, then returns to 0. 1 left / 2 right send CGW1 only, 3 left / 4 right CGW1 and `0x5B6` together, 5 left / 6 right `0x5B6` only. 3-6 are the K5 DL3 exterior lamp test: they start only on a car with a stock `0x5B6`, and Panda admits them only standing still and not engaged. Check from outside the car that the exterior lamps flash; if only the cluster lights, that value does not work on this car. Results are kept in the table in [Indicator adapters](indicator-adapters.md#classic-cgw1).

`CcncClusterDisplay` (default `0`) adds extra items to the CCNC cluster frames that openpilot re-sends. This needs Hyundai/Kia/Genesis CAN-FD with camera SCC and openpilot longitudinal control (`HyundaiCameraSCC` 1 or 2), and the camera's 0x161 frame (0x162 for the HDP icon) must have been received. `1` adds the navigation speed-limit sign and assist arrow, the auto set-speed popup, a second car ahead, the lane distance, the forward-collision picture and the lane view zoom. The stock-style display itself (lane visibility, steering state, the target-gap ring, engage popups, selected openpilot alert texts, the HDP icon and the traffic-light background) has no setting: see the [always-on changes](#always-on-changes).

With CAN-FD CameraSCC, openpilot longitudinal control and corner radar enabled, valid CAN, Drive, released brakes and speed above 10.8 km/h allow periodic requests to switch on stock SCC MAIN. This applies independently of AutoEngage and Carrot cruise engagement, and these requests stop once MAIN is on. SET and standstill-resume requests retain the existing Carrot cruise engagement requirement. With CAN-FD CameraSCC and openpilot longitudinal control, the OEM SCC MAIN state used for cluster display is tracked separately from Carrot engagement intent. Steering activation follows AutoEngage initialization and the existing driver-button settings.

With `HyundaiCameraSCC=0` and no camera-SCC configuration already applied to the vehicle, receiving `SCC_CONTROL` (CAN-FD) or `SCC12` (classic CAN) on the camera bus during the current onroad session adds **Enable CameraSCC** to the CAN error alert. This is bus2, or the corresponding camera bus with multiple Pandas. The hint uses reception history and does not establish the cause of every CAN error. It never changes the setting automatically; existing disengagement and engagement blocking remain active. Select the mode appropriate for the vehicle and wiring while stopped, then verify it in the next onroad session.

`SpeedFromPCM` defaults to `2` (curve/camera deceleration) and affects PCM speed selection and button spamming. With mode `3`, Toyota/Lexus use stock set speed without changing longitudinal-control mode. For `TOYOTA_RAV4_TSS2_2022` using PCM with direct longitudinal control, mode `0` also applies valid stock set-speed changes and cruise resume while preserving lower deceleration targets. See [button transmission details](buttons-presets.md#button-spam). On Hyundai, Kia and Mazda cars with stock cruise, `0` or `3` makes the stock set speed follow the speed openpilot plans, so the gap, acceleration and stop settings are listed once the web page is reloaded (`3` uses the planned speed only while stopping). `StopGoLongAssist`, its two strengths and `AChangeCostStarting` are listed on every car with stock cruise: whatever `SpeedFromPCM` says, they move the moment at which the automatic resume is pressed.

For dPath RadarD, `EnableRadarTracks=-2` is the vision-only experiment; `-1` always uses SCC without vision matching; `0` also always uses SCC; `1` matches front radar without SCC; `2` matches front radar plus low-speed SCC; and `3` uses SCC unconditionally after front-radar/vision matching fails. Matching modes use central vision at probability `0.40` or higher when matching fails. Modes `-1`, `0`, and `3` use vision only when SCC is absent. All SCC association ignores lateral position. SCC-only modes `-1` and `0` apply no additional dPath gate to vision fallback. Legacy Mando radar variants with 32 or 64 slots are handled automatically. A new stationary front lead requires vision or a matching corner detection; continuous front-radar observation alone cannot authorize it. When a separate measured moving target agrees with the visual position and speed, that vision cannot authorize or retain a different stationary reflection. Corner corroboration must match the selected stationary object itself. For a front candidate without corresponding corner corroboration, a vision-support interruption beyond the permitted brief hold resets both the pending object and its confirmation time before confirmation starts again. An already selected moving front can remain L1 within a bounded vision-uncertainty range while the same measured track stays physically continuous; a fixed 8 m difference alone no longer discards it. A new nearer match can replace it immediately, and gaps or physical jumps reset this allowance. A distant stopped front can qualify on a gentle curve through continuous measured radar history and repeated visual position agreement. Continuous corner position/speed evidence participates in that decision. Confirmed stationary fronts can bridge visual-range noise within distance and time limits while publishing radar distance and speed.

`RadarTrackFlip` offers `0: Normal` (default) and `1: Invert left/right`. It inverts both lateral position and lateral velocity of front radar tracks for lead selection and display, preserving SCC, corner radar and vision. There is no automatic inversion by vehicle model; use it only after confirming a left/right mismatch. Restart the vehicle or reboot the device to apply it at the next OnRoad start. See [radar left/right inversion](radar.md#radar-track-flip).

In versions supporting Bosch MRRevo14F reception, detecting the Bosch message group on a Bosch MRRevo14F candidate platform (vehicle-validated only on the Elantra AD) with `EnableRadarTracks=1`–`3` enables passive reception of tracks already being transmitted, skipping startup radar-activation UDS writes and SCC ECU communication disabling. `EnableRadarTracksResult` is not updated; check actual reception, CAN validity and radar errors. Separate blinker ECU communication-disable requests and periodic tester-present diagnostic keepalives still follow their existing conditions. Passive reception does not mean all vehicle control is disabled. See the [Bosch passive reception exception](radar.md#bosch-passive-reception).

In modes `EnableRadarTracks=1`–`3`, a confirmed departing front lead can receive bounded future headway relief in ACC when outward radar motion and a visual switch to a farther vehicle agree. See [predicted CUT-OUT behavior](radar.md).

`CarrotRadarMode` continuously tracks vehicles with the front and corner radars to detect cut-ins, then matches camera and radar information in a new way to select the vehicle ahead. On vehicles with neither corner-radar nor radar-track support, it behaves the same as the existing mode. It can change acceleration and braking, so enable it only on the same vehicle after completing validation. The value is latched when the next OnRoad session starts, so end the current drive and restart the vehicle or reboot the device after changing it. The previous `RadarMotionMode` value is migrated to the new name once on the first startup after updating.

`CarrotRadarCutInSensitivity` controls only Carrot Radar Mode CUT-IN detection: `0` disables it, `1` is insensitive, `3` is normal (default), and `5` is very sensitive; `2` and `4` are the intermediate levels. Levels `1` through `5` require `0.50`, `0.40`, `0.35`, `0.25`, and `0.20 s` of continuing measured motion evidence, while the physical future prediction remains fixed at 5.0 seconds. A front-radar track with at least 0.50 m of strongly one-way progress in its recent measured history may receive at most one 20 Hz radar-frame credit so timestamp quantization does not discard a completed dwell; small adjacent drift does not. It does not affect conventional radar mode or `EnableCornerRadar`. The value is read at the next OnRoad start, so restart the vehicle or reboot the device after changing it.

`CommaPedalEnabled` defaults to OFF. It permits the Comma Pedal longitudinal path on vehicles without ACC carrying the `CC_ONLY_CAR` flag when explicit vehicle configuration, device CAN reception, and the existing control and safety conditions are satisfied. It works only while the vehicle's **Cruise ready is off**; when Cruise ready is on, OEM cruise control takes priority and Comma Pedal control is unavailable. The shared protocol is reusable; the supplied DBC, tuning, and safety profile are for Kia Ray EV. Other vehicles require their own configuration and never inherit the Ray values automatically.

A saved change takes effect at the **next vehicle-parameter initialization**; it does not switch the running control path immediately. Comma Pedal operation on CarrotPilot has not yet been validated in a vehicle. Pedal firmware and voltage calibration are unchanged. See the [Comma Pedal diagnostic guide](../../comma_pedal.md) for the observations required at each stage.

`HardwareC3xLite` must remain off on standard C3 and C3X hardware. Enable it only on a C3X Lite, then reboot the device. The setting skips the unavailable amplifier so startup is not delayed by I2C retries, uses the GPIO buzzer for alerts, disables `micd`, `soundd`, and `loggerd`, and turns off `RecordAudio`. Normal route logging is unavailable while this hardware mode is enabled.

<a id="display"></a>
## Display

Display contains 34 settings. External-HUD settings control the layout and output of separate display hardware.

`ClusterHud` (External HUD Display) switches a **direct USB HUD** on or off. A HUD connected to Jetson starts automatically even when this value is `0`, and normally turns its display off with ignition. Use the existing always-on `ClusterHudDebug` modes to keep it visible offroad. Brightness and layout settings also apply to the Jetson HUD.

ESP32-S3 Wi-Fi display support has been removed. Connect the USB display to Jetson. Supported receivers accept HUD, navigation and signal information over bounded USB transfers during inference; older receivers keep Wi-Fi until updated. Update through Git Pull and reboot both devices when the Jetson runtime changes.


The Jetson HUD shows the highest internal sensor temperature below `jetSON`, or in the upper-right corner in full-screen navigation/graph modes. If temperature data has not refreshed for three seconds, it shows `--°C`. A top-strip temperature warning starts 5°C below each sensor's configured thermal limit; reaching that limit shows an overheating warning. For example, a device configured to throttle at 99°C warns from 94°C. Check the fan and ventilation when warned. Vehicle driving alerts take precedence, and Jetson temperature remains separate from device temperature/memory statistics. This feature requires updated Jetson HUD software.

With `CarrotVisionEnabled` on, the external HUD and web camera view can be used together. Simultaneous video use may increase device load. See the [Carrot Web guide](carrot-web.md).

| Group | Parameters | Purpose |
|---|---|---|
| Information | `ShowDebugUI`, `ShowTpms`, `ShowDateTime`, `ShowDeviceState`, `ShowLaneInfo`, `ShowRadarInfo`, `ShowPlotMode`, `ShowNavMap` | Debug, tire, time, lane, radar, and route information, map |
| Path | `ShowPathMode`, `ShowPathColor`, `ShowPathColorCruiseOff`, `ShowPathModeLane`, `ShowPathColorLane` | Path shape and color by driving state |
| Brightness/on-road view | `ShowCustomBrightness`, `CarrotUiRenderer`, `ShowModelView` | Brightness, driving view choice and camera/model composition |
| External HUD | `ClusterHud`, `ClusterHudBrightness`, `ClusterHudOrientation`, related `ClusterHud*` settings and `ShowCameraWithCluster` | Supported TURZX HUD layout, live brightness, screen rotation, camera, radar, and encoder options |

For RAV4 2022 with the ARS display stream, `ShowRadarInfo=3` on the standard device
driving screen also shows adjacent-lane objects separately from control leads. Modes 1/2
and other receivers retain their behavior. A marker does not mean braking-target selection
or Toyota corner-radar support. See the [display conditions](radar.md).

USB external HUD output is fixed at **10 FPS**; while the eGPU is active, rendering, encoding, and USB output switch to **5 FPS**. Changes to eGPU activity apply automatically; changing the H.264 encoder rate restarts the HUD. `ClusterNaviMapFps` remains a separate setting for Android map input.

Onroad, the main UI uses CPU 6 and the external HUD uses CPU 7 with low-priority normal scheduling (nice 19). Offroad, both return to CPUs 0–3 so CPUs 4–7 can enter power save; always-on debug output follows the same rule. FPS selection, CPU selection, and realtime priority settings have been removed, and previously stored values are ignored. Actual refresh rates may fall below the output cap under load.

`ShowNavMap` shows a Mapbox map at the right of the driving view, heading up: `0` off, `1` minimap (navigation night map), `2` satellite map, with the route drawn in blue when there is one. It needs a Mapbox Public key. mapsd downloads the tiles and keeps them on the device for 30 days (up to 256 MB); the screen decodes a tile only when it comes into view and moves and rotates it on the GPU.

`ShowPlotMode` selects an on-road diagnostic graph; `0` turns it off. Modes `4` and `5` both use the primary lead vehicle (`radarState.leadOne`), and the mici device display also updates these graphs when the lead message values change.

| Color | `4`: Lead acceleration/relative speed | `5`: Lead acceleration/jerk |
|---|---|---|
| Yellow | First planned ego acceleration `longitudinalPlan.accels[0]` (m/s²) | Actual ego acceleration `carState.aEgo` (m/s²) |
| Green | Estimated lead acceleration `leadOne.aLeadK` (m/s²) | Lead acceleration `leadOne.aLead` (m/s²) |
| Orange | Relative lead speed `leadOne.vRel` (m/s) | Rate of change of lead acceleration `leadOne.jLead` (m/s³) |

Negative relative speed means the gap is closing; positive relative speed means it is opening. Lead values display as zero when no lead is detected, and this setting changes only the diagnostic display, with no effect on vehicle control.

**Onroad Graphics** (`CarrotUiRenderer`) defaults to Legacy (`0`). Select `1` (Modern) and reboot for the new driving view on comma 3 and 3X: speed, lead distance, lanes, turn guidance and alerts are laid out differently, Home and Settings stay the same. The previous screen shows if the installed version has no Modern library or Modern fails, and while the map panel (`ShowNavMap`) is on. **It has no effect on the comma 4 screen, so the menu does not show it there.**

**Carrot Web Version** (`CarrotWebMode`) defaults to the current web (`0`). Select `1` and reboot for Modern. See [connection and recovery](carrot-web.md#web-version).

`ShowCameraWithCluster=0` keeps the existing default: while the external HUD is connected, the on-device camera is hidden. Set it to `1` to show the on-device camera video.

**Three quick taps on the C4 driving screen save a bookmark.** Leave no more than 0.3 s between the taps. `Bookmark Saved` shows for a moment; a more urgent alert keeps its place. When storage runs short, the log segment of that moment and the two before it are deleted last (for the five newest bookmarks). One tap still goes home at once. Two quick taps also go home; to open the settings from there, tap again after 0.3 s.

**The C4 driving screen is the same for everybody.** The radar speeds of the cars around, the driver's eyes (also without cruise) and the information at the top (CPU, SR, Route) always show, the clock does not, and the camera and the lanes/path are drawn together. So the C4 settings menu of the current Carrot Web has no `ShowRadarInfo`, `DmPreviewAlways`, `ShowDebugUI`, `ShowDateTime` and `ShowModelView`, nor `ShowTpms`, `ShowDeviceState`, `CarrotTireTrajectory` and `ShowNavMap`, which neither the C4 screen nor the current Carrot Web uses. Values stored earlier are kept, but the C4 screen does not follow them. On a C4 the driving view of the current Carrot Web draws the radar information as `3`, and the external HUD always shows its clock, as by default. The new Carrot Web (`CarrotWebMode=1`) keeps its own menu and uses the stored values in its own driving view. C3/C3X are unchanged. While the external HUD is connected, `ShowCameraWithCluster=0` hides both the camera and the lanes/path on the device.

`ClusterHudBrightness=0` follows camera exposure automatically; values `1` through `100` select fixed brightness. `ClusterHudOrientation` supports only `0` (0 degrees) and `2` (180 degrees); values `1` and `3` are ignored. The running TURZX process checks both stored settings every 100 ms. Brightness applies live; a managed H.264 orientation change automatically restarts the HUD and applies it through the capture-compatible stream setup.

`ClusterHudPanelLayout=0` places the driving view selected by `ClusterHudCameraViewMode` on the left and the information panel selected by the screen, debug, and navigation state on the right. `1` swaps them, placing information on the left and the driving view on the right. The running HUD applies the setting within about one second without a restart. Modes without two side regions, such as the full-screen graph and full-screen navigation, are unchanged. `ClusterHudDebug` forces always-on output and optional debug UI or navigation input; any resulting debug or navigation information panel follows the selected layout.

While the external HUD is connected over USB, `ShowCameraWithCluster=0` switches the on-device driving view on both regular C3/C3X hardware and mici to a black background and skips camera-video and model-path rendering. Setting it to `1` removes that connection-specific suppression and uses the normal on-device camera and on-road rendering path. A live change takes effect within about five seconds. Speed, speed limit, driver state, alerts, and the driving-state border remain visible with either value, and the option has no display effect after the external HUD disconnects. With value `0`, `camerad` and model input continue running; only duplicate rendering on the device display is reduced.

The final `ClusterHudScreenMode` layout is:

- `-1` uses the full width only in 3D camera views `0` and `1`, with no information panel or world shift. Left-side HUD items retain their margins, right-side gauges and TPMS align to the physical right edge, and the clock, world, and turn signals use the full-display center axis. In road-camera view `2`, it behaves exactly like mode `0`, including automatic navigation/report selection and `ClusterHudPanelLayout`.
- `0` is the default screen. It shows navigation while live navigation is received and automatically shows the driving report otherwise.
- `1` is the general live-debug screen, grouping delay, torque, steering, and lateral-plan state into four 2×2 cards. In 3D camera views, the world and driving HUD use the same 1124 px driving region as mode `0`, while the four cards fill the opposite 792 px information region. The acceleration, steering, fuel, and DEF gauges plus TPMS remain inside the driving region's right edge.
- `2` is the fixed system-debug screen. Its detail card shows the network address, output resolution/frame rate, camera state, memory capacity, and per-core CPU use. Its system-health card adds 2×2 circular gauges for CPU load, temperature, memory, and disk use, plus the device pitch/yaw target and numeric angles. In 3D camera views, the world and driving HUD use the same 1124 px driving region as mode `0`, while both cards use the opposite 792 px information region. It remains fixed regardless of connected, live, disconnected, or debug navigation state and never switches automatically to navigation, `NAVI DISCONNECTED`, the route overlay, or the driving report.
- `3` disables the driving scene and shows the `ShowPlotMode` graph at large size.
- `4` fits the 3D world and driving HUD into the same 1124 px driving region as mode `0` and uses the complete opposite 792 px information region for the graph. The acceleration, steering, fuel, and DEF gauges plus TPMS remain inside the driving region's right edge. Swapping the panel layout exchanges the graph and driving regions together.
- `5` always shows the driving report.
- `6` shows external navigation fullscreen.
- `7` keeps the driving view on the left and the grayscale Nav model map on the right. It preserves the camera/3D view, speed, steering information and alerts while reusing the shared map image. Missing route, GPS, or map data produces a black image or waiting message. The display refreshes at most twice per second; this setting does not select the driving model.

`ClusterHudScreenMode=5` shows a live driving report in the information panel. In default screen mode (`0`), the same report is shown automatically while no live navigation is being received, and the navigation panel returns when reception starts. The report background, cards, outlines, primary text, secondary text, and unavailable-value colors follow the active `ClusterHudTheme`, including Auto, Dark, and Light modes. Its large card summarizes driving time, distance, average and maximum speed, the automated-driving ratio, maximum acceleration/deceleration, and hard acceleration/braking/corner counts. The small card presents CPU load, temperature, memory, and disk use as a 2×2 set of circular gauges. Its lower target plots the stored device pitch (P) vertically and yaw (Y) horizontally relative to the calibrated center while retaining the numeric angles. The driving area retains the branch, network address, and frame-rate status; the core-usage text is omitted when it would overlap the report. In road-camera view, detected vehicles are enclosed by transparent rounded frames whose border retains the existing detection color; ungrouped radar detections use smaller transparent rounded markers in their source color. Vehicle frames use one lightweight outline, and frames that would be partially projected at the screen edge or stretched by a noisy radar heading are omitted.

The external HUD follows the device `LanguageSetting` and updates driving-report, driving-mode, and navigation status labels live in Korean (`ko`) or English (`en`). Other language values, including Chinese, fall back to English. With `IsMetric` enabled, vehicle/cruise/limit speeds, navigation, radar labels, and the driving report use `km/h`, `m`, and `km`; with it disabled they are converted to `mph`, `ft`, and `mi`. Acceleration and temperature remain `m/s²` and `°C`. Both settings are polled about once per second and do not require a HUD restart.

The enlarged driving-mode text beside the speed display has no background or border and remains above the final speed digit. Its text is green for Efficiency, orange for Safety, white for Normal, and red for High Speed. The gear badge also has a transparent center, retaining only its letter and outline. The upper-left steering/LFA, Wi-Fi, and clock row keeps extra outer and inter-icon spacing, and the speed-limit sign is offset slightly left.

`ClusterHudTheme=1` (Dark) renders the normal HUD's empty background in the same pure black used behind maps and while navigation is disconnected. Auto (`0`) uses the same dark palette from 18:00 to 06:00. The road, gauges, and regular information panels retain distinct dark shades for separation and readability.

On Hyundai/Kia CAN-FD hybrids, the external HUD's green `EV` indicator is enabled only when ECAN `0xFA` and `0x230` are both present with DLC32. It decodes the four-bit hybrid power-flow mode in `0x230` and shows `EV` for the observed motor/regen modes 1, 2, and 6. The normal HUD shows it between vehicle speed and cruise-set speed; full navigation intentionally omits it. The indicator remains hidden for other mode values and when the capability or sample is missing, invalid, or stale.

The normal external HUD also shows the current driving mode beside the traffic-state dot above vehicle speed. `MyDrivingMode` value `1` is a green Eco badge, `2` an orange Safe badge, `3` a white Normal badge, and `4` a red High badge. The badge is hidden for an unavailable, invalid, or stale `longitudinalPlan` and for values outside that range; full navigation omits it. While Carrot Cruise is on, a green `Carrot` replaces the badge, gray while an automatic section waits. This label does not need a `longitudinalPlan`. The adjacent red or green dot is an independent model traffic-state indicator, not a driving-mode state.

The normal and road camera HUDs use the same fixed TPMS position below the acceleration, steering, fuel, and DEF gauges. The pressure font size is unchanged, with each value placed inside one of the enlarged tires of a simple toy-car diagram. The whole display is hidden only when all four pressure values are unavailable; an individually missing value shows `--`. Pressures below 31 psi are red, and no surrounding card or outline is drawn. When external navigation is active or its dashboard is connected, a green `NAV` appears below the Wi-Fi icon instead of the former lower-right `NAVI` label. The center clock, EV indicator, and fuel/DEF gauges remain unchanged.

### Carrot Vision AR and replay navigation events

Carrot Vision provides separate **Show AR** and **AR debug** controls outside the `carrot_settings.json` catalog. **Show AR** overlays driving guidance on the Vision video and requests the additional real-time data only while it is enabled. **AR debug** adds a troubleshooting panel with sign, anchor, and draw counts, the current blocking reason, and copyable history.

The Replay event timeline also identifies Carrot Navi connection and route-session changes, current and next maneuvers, lane guidance, road-safety alerts, average-speed zones, traffic signals, and intersection guidance. These entries are labels for reviewing transitions recorded in the replay.

<a id="system"></a>
## System

The 12 system settings cover recording, power, network, maps, sound, and software menus.

| Group | Parameters | Purpose |
|---|---|---|
| Recording and power | `RecordRoadCam`, `MaxTimeOffroadMin` | Road-camera storage and delayed shutdown |
| Network and map | `CarrotWebMode` | Carrot Web version. The current Carrot Web also takes the Mapbox keys here |
| Sound | `SoundLanguageSetting`, `SoundVolumeAdjust`, `SoundVolumeAdjustEngage` | Prompt language and volume |
| Software | `SoftwareMenu` | Carrot Web software-menu availability |

Check storage use for recording and network use, heat, and privacy before enabling live streaming.

`SoundVolumeAdjust` changes general sound volume. DM's first audible warning has a 70% minimum output gain; its final warning always uses 100%, regardless of volume settings or ambient-noise attenuation. The preceding visual-only notice remains silent. See [driver monitoring](driver-monitoring.md) for details.

Experimental DM switches to standard monitoring for 20 seconds only when moving traffic first appears after an absence. Additional vehicles do not extend it; experimental monitoring then resumes, with no empty-road bonus while traffic remains.

<a id="always-on-changes"></a>
## Always-on changes (no setting)

These fixes apply without any setting.

CCNC cluster, on the cars described for `CcncClusterDisplay`:

- HDP gap: while HDP is active, the cluster shows the real gap bars (previously always 4). Gaps 1–3 use the HDP spacing style, and a gap change shows the stock "distance N" popup for 2 s.
- Side objects: a corner box that the stock frame shows with distance 0 is drawn as the grey car.
- Standstill icons: while engaged with steering enabled, the steering and lane-change icons stay on at standstill, where steering pauses.
- Stock-style display: a lane line that neither the model nor the camera sees is not drawn, and a line the camera reports as dashed is drawn dashed (IONIQ 5 PE, Azera / Grandeur GN7, EV4). The lane is highlighted by steering state, the lead ring sits at the gap openpilot keeps (white when not cruising), engaging and releasing cruise show the stock popup for 2 s, and some openpilot alerts show as stock texts. The HDP icon is on while cruise or steering is active (IONIQ 5 PE, Azera / Grandeur GN7, EV4).
- Traffic-light background: red while openpilot detects a red light, green for 2 s after it turns green.
- Lane-change holds: the background flashes red while lane changes are held off after a roundabout sign. In a no-lane-change tunnel, a turn signal while steering shows the tunnel-not-operable text (IONIQ 5 PE, Azera / Grandeur GN7, EV4).

Hyundai/Kia CAN-FD with camera SCC and openpilot longitudinal control:

- Set speed and gap sync: while engaged, with the stock SCC in normal cruise above about 11 km/h, short +/−/GAP presses on the camera bus keep the camera's set speed and gap equal to openpilot's. A device drop-out then leaves the car at the same speed and gap. Not on cars using the 0x10B `CRUISE_BUTTONS_ALT2` message, and it waits 1 s after any driver button press.
- Restart hand-over: if the stock SCC is cruising when the device (re)starts, the car keeps cruising and openpilot engages at the stock set speed. It is checked only in the first 30 s, and any cancel or MAIN press ends the wait.
- Paddle stop: openpilot's SCC output stays off for 0.3 s after the paddle reads released, so a held paddle's brief release readings do not re-engage it.

Other:

- Signal stop: while slowing to a signal stop (`e2eStop`) below 3 m/s, a green or off frame no longer ends the stop. Once stopped, green starts the car as before.
- Carrot Radar: for 3 frames after the camera lead jumps, a new stationary radar track 3–40 m short of a moving central front track is not taken as the lead at once. It must pass the stationary confirmation.
- Hyundai/Kia steering: driver torque shorter than 0.3 s while steering no longer counts as a repeated override, so it does not lengthen the steering recovery.
- CAN error alert: the second line names up to two timed-out messages.
- Build: a power cut during a build requests Rebuild All at the next boot. On comma four, empty object files from a failed build are removed and the build retries once without the cache.
- panda: rejected-send debug prints are limited to once per second, and pandad reads at most one debug buffer per call, so a print flood no longer makes the panda go SILENT.

## Signal Assistance Mode (Trial)

`SignalAssistMode` defaults to `0`. Mode `0` disables auxiliary recognition, display and control; `1` enables recognition throughout driving, display, alerts and the stopped-red departure veto; `2` also enables moving-red preparation. Modes `1` and `2` display observations even when longitudinal control is inactive. The ring shows recognition and the centre dot shows actual assistance. Previous results dim for at most two seconds from capture, then turn unknown/gray; this display memory is never a control input.

On comma 4 (1344×760 camera), a dim green lamp is checked again while standing in D, and a green after a red that only showed as a yellow halo is confirmed by looking back at earlier pictures. Both only turn the on-screen colour green; they never release the stopped-red departure veto or affect deceleration preparation. In Park with driving assistance off, image analysis rests until you press the brake or shift out of Park.

A new stop for a light begins when the driving model plans to lose more than 30 % of the speed or to come down under 11 km/h. In modes `1` and `2` the colour the camera names decides as well.

- With a red in the last second the model's plan is enough from 40 km/h on. Below that the score described here must be high as well.
- With no red a stop begins from 35 km/h on, when the model has planned for 0.5 s to stop at the same place (over 40 % of the speed lost, or under 11 km/h) and the score is high.
- The score says whether the car will really stand at the end of the plan. It was learnt from real drives. A plan that ends almost at a standstill or brakes to its end raises it, and so does a red. A plan that speeds up again at its end (a hump, a bend), a far one and a road without a speed limit lower it. A turn signal does not change it. In mode `0`, or while the camera names no colours, the score alone decides. A stop asked for with the paddles does not use it.
- Where the road bends and the planned stop lies more than 5 m to the side, a stop begins only with a red, up to a quarter of the distance.
- Where the stock navigation knows no speed limit (alleys, housing estates) a red or a yellow is always needed, unless a turn signal is on.
- A green with no red beside it ends what an earlier red says. A green that went out less than 3 s ago counts as a yellow: then the model's plan is enough at any speed.
- None of this applies to a stop that has begun.
- The same holds below 9 km/h: with neither a red nor a yellow no stop begins.

The accelerator ends a stop for a light at once. After its release the car slows down again when the camera's red and the model's plan to stop go on for 0.5 s, or when the model plans for 0.5 s to come down under 11 km/h with no car ahead, unless that takes more than 3 m/s². A second press at the same light, however soon after the first, means that you want to pass: then no stop begins for 10 s. That goes for a right turn as well: a turn signal alone does not pass the red. Presses with the cruise off do not count, and switching it off ends the 10 s: once it is on again, the car slows down for the red at once. Not so when the engine mode switches the cruise on again by itself (see `VirtualShiftTest`): if the pedal that ended the stop is still down then and is held for more than 0.5 s in all, no stop begins for 5 s from its release. After that, until 10 s from the press, one begins only if the stop goes on for 0.5 s and takes no more than 2 m/s².

While standing, a left arrow lit for 0.7 s beside the red lifts the departure veto and sounds the green chime once, if the car stood through more than 2 s of green on the same signal with no car ahead, if the driving model has expected a left turn for 1 s (it does in the turn lane), or if after 2 s at a standstill it has wanted to go since the arrow is lit. No turn signal is needed. The car starts by itself only when the driving model wants to go; otherwise press the accelerator. Steering through the turn is up to the driver. When the arrow goes out the red counts again.

The camera takes a red light for a signal only if it hangs more than 0.5 degrees above the road and high for its size (0.16 degrees per pixel of its height), and is clearly redder than brick or yellow paint. Several red lamps side by side are no signal. That leaves out most brake lights, walls in the sun and yellow signal housings. Road signs with LED text and red lights far away can still be taken for a red.

In modes `1` and `2` the car also keeps its lane when the car ahead turns off to the left at a junction with lights, instead of following it. This limits left steering to the lane for 3 s at most, at 8 to 50 km/h in laneless driving, when a green was in view in the last 8 s, no turn signal, navigation turn or lane change asks for the left, and the path turns away from the lane although the lane lines ahead have not bent to the left in the last 4 s. A path that only shifts aside, to pass a standing car, is left alone. On ramps and winding roads the lines bend first, so nothing changes there and no turn signal is needed. A turn signal, or steering left yourself, ends it at once.

`NooSignalStop` defaults to `1`. It only acts with a model that has the NOO auxiliary outputs (`noo_aux`): the model's traffic light colour and stop line distance stop the car 2 m before the line. A red needs probability 0.9, a stop line three consistent sightings (dead-reckoned with the car speed while unseen, dropped after 40 m without a sighting; once within 20 m it is kept until passed, not replaced by the line across the junction), and since the model distance is a few metres noisy the newest distance is used as is. Red for 0.2 s and 4 frames with the line within 80 m and stoppable within 3 m/s² starts it (too close is not started); green for 0.5 s releases it. The gas releases that light only: a red is taken again after 3 s without one, a confirmed green, or driving past that stop line and at least 30 m (an unprotected left is one press). The brake is not a release. A light lost for 2 s while moving releases it; standing at the line the stop holds until green or the gas. Turn guidance is used only when its point is at this stop line's intersection (-10 to 50 m past the line, or within 60 m with no line): a left turn or U-turn counts a red with the left arrow as green and a straight green without it as red; a right turn ignores the light. Teslas keep their CAN stop line. Model values are logged as `nooAux`, decisions as `nooStop` (reasons `stopping`, `holding`, `green_released`, `driver_released`, `too_late`, `signal_lost`, ...). Experimental, not yet verified on the road.

`NooLaneLineGuard` defaults to `0` (off): on the 12-09 drive (00000d14) the auxiliary head read solid on 70-100% of automatic lane change requests and held them. With a model that has the NOO auxiliary outputs (`noo_aux`, N16 KR NOO2), the left and right line kinds it sees (solid, dashed, yellow; smoothed about 0.7 s, blocking from 0.6 and released below 0.4 or when dashed) make a lane change toward a solid or yellow line wait instead of starting; it starts once the line is dashed. `1` holds automatic lane changes (ATC, navigation, pocket, carrot command) only, `2` the driver's blinker changes too, `0` is off. A lane change already started is not stopped. Frames without the auxiliary outputs never block. The existing `LaneLineCheck` (car CAN line types) still applies. The estimated lane (`laneIndex`: a left yellow line for 1 s is lane 1, a right white solid edge for 1 s with TMAP's lane count is the last lane, then ±1 per lane change, not re-anchored during a lane change and for 3 s after) is logged only, not used for control. All of it is logged in `nooAux` (`leftLine`, `rightLine`, `leftBlock`, `rightBlock`, `lineProbs`, `laneIndex`, `mapLane`, `laneChanges`). The turn desire timing (recognizer stop line, TMAP) is unchanged: holding turns on the auxiliary stop line and lines was tried and turned off after the 12-09 drive, where it kept turns from happening (stop line jumping 8-24 m, right solid 0.97-0.99 up to the junction). Experimental, not yet verified on the road.

Signal assistance was built for the 1344×760 road camera (OS04C10). With the 1928×1208 road camera (AR0231/OX03C10, most comma 3 and 3X units) the frame is scaled to 1344 wide and its middle 760 rows give the same view, and distances use the focal 2648×1344/1928 (about 1846 px). On logged fcamera stops this detector found the red while stopped in 68% of day and 47% of night frames.

[Model Speed Deceleration Assist](speed-deceleration.md#model-v-signal-decel) (`ModelVSignalDecel`) is a separate, default-off switch for closed-course trials on any vehicle with openpilot longitudinal control. With Signal Assist 2 and traffic light detection enabled, it can help slow for up to three seconds when red-light evidence and a predicted slowdown coincide on a bend. It stays on across drives until you turn it off. Switch it off before entering public roads. It can slow unnecessarily or miss a light. Brake whenever needed.

The stopped-red departure veto is limited to stopping and creeping at up to 5km/h. Above 5km/h, its previous stop memory is cleared so losing a lead after departure cannot reactivate that stop. This does not confirm green or authorize acceleration; normal model and lead control and explicit driver holds remain active.

Mode `2` gradually requests acceleration toward approximately −0.5m/s² after qualifying red evidence, with no lead, pedal input or turn and a speed above 5km/h and below 82km/h. At night, at least two persistent red lamps must have compatible placement and road-direction support; inferred housing size is not used as a stopping distance.

Preparation releases when red evidence disappears or conflicts with green. The existing driving model still controls stopping toward the stop line; this trial does not guarantee deceleration or stopping at every red signal.

## Safe adjustment order

1. Record the current value in Carrot Web.
2. Save both a baseline profile and a file backup.
3. Write down the parameter, previous value, and reason for the change.
4. Change only one item by one `unit` step.
5. If a restart is required, restart only while parked and off-road.
6. Repeat the same test in a permitted, controlled environment.
7. Restore the previous value or baseline profile immediately if the result is worse or unclear.

See the Wiki [Tuning introduction](https://github.com/ajouatom/openpilot/wiki/Guide-Tuning) for the recommended steering and longitudinal adjustment order.

### Nav map and destinations on carrot-wip

Open **Tools ? Nav Map / ?? ??** in Carrot Web to view the map, search/select a destination, or clear it. Register a Public key under **Settings ? Network ? Mapbox** first; this feature does not need a Secret key. Destinations survive restart. Waze speed limits and camera alerts can be used alongside Mapbox routes and turn instructions. A connected Carrot navigator takes priority for speed, TBT and route; a missing Carrot route is never replaced with saved Mapbox geometry.

The map is generated onroad with usable position and guidance. USB screen mode `ClusterHudScreenMode=7` displays the same image beside the driving view, on the right. N16 Nav uses navigation inputs on both eGPU and Jetson. Springbock NOO v8 uses them on Jetson only. Flip Flop, Light speed, Light speed 2 and standard Springbock do not support NOO; the internal model (CD210, Cheddar, POPv2, North Dakota or DTR6, chosen in Carrot Web) and the driver-monitoring model are independent. Mapbox search, directions and tiles require network access and a suitable account/key. Search requests use Permanent Geocoding so selected destinations can be saved. See [design and validation limits](../../nav_model_integration_20261012.md).
# Lead brake lamp observation (trial)

The `dev-md` candidate can forward saved Wi-Fi profiles privately to a compatible host during preparation. Passwords do not enter status files or logs. Host preparation and verified legacy-model transfer run offroad and stop on cable loss.

This is display/logging only, with no braking, stop or departure command.
The new Params key requires the normal build after updating. The current road
camera supplies 20fps. Reduced processing overhead does not establish sustained
20Hz detection; this change does not promise 20Hz or 50Hz detection.

## Automatic turn signals (supported vehicles)

`AutoBlinkerControl` — Settings > [Joongyu Lab](#joongyu-lab) > Turnlight Settings > [CAN-FD] External device Jetson·B1. Default: 0. External output uses the existing supported USB2CAN/B1 profiles. Cruise CANCEL stops automatic indicator requests and releases an automatic hold. Parking maneuvers no longer trigger an indication until SET/RES or +/− clears the cruise cancel state. The stock lever and explicit Bluetooth indicator buttons remain available.

Confirmed USB2CAN/BT2CAN TBT holds retain the existing receiver driver_override handling. A verified physical lever operation on Panda/SPAS ends the TBT hold.

ATC indication starts at audioTurn and persists through stops. A fresh cue can start at a full stop in Drive when lateral permission remains valid and steering is fault-free. After the receiver confirms send completion, both lamps staying off for 1.5 seconds permits one recovery attempt per turn, including an initially unlit request. Driver cancellation, communication failure or an unconfirmed send forbids retry. A fresh opposite-turn cue waits at most three seconds for physical completion of the preceding turn.

When a usable TBT point and raw vehicle GPS are available, passage evidence supplements physical turn completion. Continuing straight sufficiently beyond a closely passed point cancels the indication without replaying the same audioTurn. Accuracy, continuity and direction checks disable this location-based cancellation for poor GPS, missing points or curved approaches. Fresh navigation status reporting guidance ended or off-route also releases automatic indication. Physical lamps and road behavior still need validation.

### Behavior

Controls physical lamps on supported Jetson USB-CAN/B1 vehicles. Operating the stock lever ends the owned request.

- **0:** Disables automatic control; Bluetooth one-touch remains available.
- **1:** Holds signals started by Bluetooth at or below 5 km/h until turn completion, and indicates from the ATC audioTurn cue through intersection stops until the vehicle turns and the steering returns near center.
- **2:** Also indicates from actual ATC lane-change start through completion. Waiting does not activate the lamps.

### Usage

Map remote buttons to Turn on left/right indicator. During a hold, the same button cancels and the opposite button switches direction.

Check illumination and cancellation while parked first. Basic one-touch remains available while driving; this setting does not change steering or lane-change admission.

### Reference

Bluetooth turn completion requires steering at least 30 degrees toward the selected turn, then returning within 10 degrees for 0.4 seconds while moving. Departure alone does not cancel; the maximum hold is five minutes. ATC turns also require at least 20 degrees of measured heading change toward the turn while moving. Stopping or losing turn desire alone does not cancel. Waiting requires continued lateral permission; driver cancellation, navigation cancellation before physical entry, and stale inputs still release the request.

USB-CAN requests the initial blink; the existing vehicle indicator-hold function maintains it. Input, vehicle-state or communication loss expires the hold request. A rapid opposite input waits for the current OEM sequence to end, keeping only the latest request for at most 3.2 seconds. Cancelling a hold may still allow the remaining OEM flashes to finish. Existing lane-change settings may react to the actual lamp input.

A hold-start request without confirmed lamp activation expires after four seconds, allowing the next button press to start a new request.

`AutoTurnControlRightLaneChange` under ATC details adds to modes 1 and 2 and triggers the physical right indicator before a TBT right turn or right fork, at 10km/h or above and within the configured distance, until turning starts. It requires the supported USB2CAN indicator setup, a right lane, fresh OEM BSD and right-front gaps of at least 5 m both now and after three seconds; existing manual/Bluetooth lane-change behavior is unchanged. The maximum setting is 2000m, with a 500m cap on local roads or when road information is unknown. See [lane changes](lane-change.md).

The ATC lane-change announcement follows the actual start. This announcement does not play for a lane change initiated by the driver's ordinary turn signal, even when navigation points in the same direction.

`ManualTurnIndicator` requests an indicator when driver steering and vehicle rotation agree. The wheel must reach 42 degrees and move at least 22 degrees from the start of steering. Detection resumes two seconds after the previous indication last renewed its hold, once both lamps have also been off for one continuous second. The setting defaults to off and can detect parking turns. [Manual turn conditions](lane-change.md)

After opposite steering ends a manual turn, the next opposite turn can retain recent steering evidence at 10km/h or above. Only the last 0.25s before rearm bridges the angle reference; the existing two-second wait, one continuous dark second and current same-direction steering remain required. Retained intent expires after three seconds without resetting ordinary fresh-steering detection.

Junction lane-position changes preserve manual turn detection, and confirmed standstill permits small negative speed-estimator noise during a hold. Current model lane-change probability also requires measured approach of both boundaries.

Manual boundary tracking checks brief boundary retreat for 0.15s. If manual-turn conditions are also met, the same indication continues through turn completion. Model-turn indication additionally requires at least 15 degrees of same-direction steering and 3 degrees/s of measured rotation.

`AutoTurnControlRightLaneChange` remains the separate ATC distance add-on. `ManualLaneChangeIndicator` detects manual lane changes from 5 km/h and retains recent driver intent for up to 1.5s. A right request requires at least 2.5 m between the right lane line and the road edge at all three sampled points. Left requests ignore centerline classification. Outer-line probability is not required. It never requests automatic steering. See [lane changes](lane-change.md).

`LeverTurnIntent` (latched lever turn intent, trial) defaults to `1` (on). With the turn-signal lever latched at or below the `BlinkerLatchedTurn` speed near a junction, it decides once per latch whether you are turning. If on the very next frame (about 0.05 s later) the lever is still latched the same way and every existing turn condition passes (lateral control, vehicle state and the rest), that latch becomes a left/right turn like the one-touch gesture and stays one until the lever is released. Otherwise the decision is dropped and never applied later. It is a trial tuned on two drives and can be wrong on new roads. Turn it off to keep a latched lever a lane change as before; only the decision log (`turnIntent`) remains. It does nothing while `BlinkerLatchedTurn` is `0`, and it needs the verified lever direction, so it works only on Hyundai CAN-FD cars with `CanfdBlinkerKick`. See [lane changes](lane-change.md).

A right manual lane-change signal cannot start if any of three estimated gaps from the right lane line to the road edge is missing or below 2.5 m. The detector checks again during a continuing approach. This check does not end an active signal or apply to manual right turns. The 5km/h minimum, driver intent, measured boundary approach, valid lane width, continuity and recent target-line confidence remain required. It never requests automatic steering. After a boundary attempt ends within two seconds, an independently confirmed same-side manual turn can create a new request; a fresh opposite boundary approach can rearm after one continuous dark second. Driver lever, opposite lamps, invalid inputs and cancellation retain priority; steering-feedback isolation remains. Left signals can still activate at a centerline and right signals at a wide shoulder. Underestimated clearance may delay or suppress a signal even if a lane exists.

During an existing manual indication, a boundary observed within 0.5m in the last 0.25s can bridge up to 0.25s of retreat. A confirmed paired lane reassignment on Panda/SPAS uses the existing two-second minimum from first submission, with rearm measured from the confirmed crossing. Opposite driver steering, stalk intervention and invalid inputs still cancel immediately. When an uncertain target boundary retreats but the opposite boundary and driver steering support continued approach, stable lane geometry must return within three seconds. Opposite driver steering and invalid inputs still cancel.

The manual lane-change indicator can request again after at least three seconds, one continuous second of lamp extinction and fresh steering/approach conditions. Automatic-steering feedback isolation remains at least 12 seconds.

An ATC recovery attempt has a new four-second activation deadline. It does not extend the five-minute maximum measured from the original request.

`ModelDesireIndicator` and `ModelPathIndicator` are separate default-off indication-only options. See [lane changes](lane-change.md) for TBT distance holding and each feature’s start/end conditions.

Manual indication projects 0.3s of measured boundary approach, advancing the centre-to-boundary threshold by at most 0.3m. Existing speed, centre-line and road-edge gates remain.

After confirmed turn entry, the TBT indicator ends its hold as the wheel returns within ±20 degrees while moving, without waiting for the remaining 30m. Pre-turn traffic-light waits remain held; see [lane changes](lane-change.md) for the entry conditions.

The ATC right lane-change distance uses 0m for off and 50m steps up to 500m. The former ON setting migrates to 250m at restart.
