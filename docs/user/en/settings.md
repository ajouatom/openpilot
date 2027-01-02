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

## Using the Settings screen

Carrot Web provides:

- **Category navigation** through category, group, and section
- **Search** by display title or parameter name
- **Favorites** by pressing and holding an item
- **Profiles** to save and restore named groups of values
- **Compare** to inspect a profile or backup before applying it
- **Reset** to restore the catalog defaults
- **File and QR backups** from the tools screen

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
| `unit` | Step used by the `+` and `-` controls |
| `default` | Initial catalog value |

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
| `StopDistanceCarrot` | `600` | 6.00 m (600 cm) base value |
| Percentage `%` | `105` | 105% |

Ignoring `x0.01`, `x0.001`, `cm`, `km/h`, or `%` can make a value appear one hundred or one thousand times larger than it really is.

## Settings map

The current `carrot_settings.json` contains **272 parameters**. The driver-monitoring exception and `NNFF` are search only; the remaining entries appear in these menus:

| Category | Count | Groups |
|---|---:|---|
| Driving control | 184 | Startup and auto, Tesla, buttons and presets, steering, speed and deceleration, cruise and following gap |
| Vehicle and hardware | 45 | Hyundai/Kia, CAN FD/HDA, radar, driver monitoring, vehicle assistance, device hardware |
| Display | 33 | Information, path, brightness/on-road view, external HUD |
| System | 8 | Recording/power, network/map, sound, software |

## Driving control

These 184 settings can affect driving behavior. Change one item at a time.

<a id="start-auto"></a>
### Startup and auto — 9 settings; Tesla — 6 settings

| Section | Parameters | Purpose |
|---|---|---|
| Startup | `AlwaysLateral`, `AutoEngage`, `DisableMinSteerSpeed` | Always-on lateral control, automatic engagement, and low-speed steering limits |
| Driving > Tesla > Tesla Features | `TeslaAutoTurnSignals`, `TeslaCanTrafficStop`, `TeslaManualLaneSignals`, `TeslaModelDesireSignals`, `TeslaModelPathSignals`, `TeslaAutoSpeedLimit` | Six independent default-OFF switches; restart required |
| Auto cruise | `AutoCruiseControl`, `AutoGasTokSpeed`, `AutoGasCancelSpeed`, `AutoGasSyncSpeed`, `CruiseOnDist` | Automatic cruise activation and accelerator-pedal behavior |

- `AlwaysLateral` permits lateral control even when cruise is not engaged. Tesla's three-finger screen contact toggles it live instead of Experimental Mode; OFF does not disengage steering under active driving control. On supported Tesla vehicles it can also steer at true standstill in a forward-driving gear; moving below the minimum steering speed remains restricted. See [Tesla engagement](tesla.md#engagement-and-standstill).
- Confirmed persistent CAN-controller errors or recurring Casper front-safety-system faults trigger an alert and disable always-on steering too; re-engagement is blocked until the fault clears.
- Always Lateral waits for the first confirmation of valid model, vehicle-parameter, pose, and other required inputs after system startup. Once confirmed, this startup check ends; later input interruptions or disengagement/reengagement do not rearm it. Existing runtime safety handling remains unchanged. Expiry of the startup waiting period alone does not pass this check.
- `AutoEngage`: `0` off, `1` lateral on, `2` lateral on with cruise ready.
- `TeslaAutoTurnSignals`: default OFF, reboot required. On supported Model 3/Y with vehicle CAN and valid physical stalk input, turn lamps start with turn desire, not navigation preparation or distance alone. Measured heading and wheel return govern completion; only confirmed turns can wait at standstill under fresh lateral permission. Automatic lane changes retain preparation-stage lamp confirmation. It does not authorize steering or departure. See [Tesla automatic turn signals](tesla.md#automatic-turn-signals) for prerequisites and closed-course validation.
- `TeslaCanTrafficStop`: independent default-OFF Tesla CAN red-light stopping; restart required. Requires actual openpilot longitudinal control and the exact supported 8-byte vision-backed APP profile, not stock TACC. Below 126 m, confirmed red adds a stop constraint; green releases only its own constraint. Signal failure requests takeover/soft-disable. Other brands ignore it; see [Tesla CAN stopping](tesla.md#can-red-light-stopping) for protocol, pedal override and closed-course validation limits.
- `TeslaManualLaneSignals`, `TeslaModelDesireSignals`, `TeslaModelPathSignals`: independent default-OFF Tesla lamp-only observations; reboot required. All require `TeslaAutoTurnSignals`, `ShareData`, fresh repeated ONNX dashed classification and supported adjacent-lane geometry above 30 km/h. Manual torque/approach can work without cruise; model desire/path predictions require active lateral control and can light early or falsely. Solid/dashed does not prove colour or traffic direction. No steering permission, navigation turn preannouncement or U-turn implementation is added; see the [Tesla guide](tesla.md#optional-lane-change-lamp-observations) for completion, timestamp and physical-validation limits.
- `AutoCruiseControl` covers Hyundai/Kia auto-cruise and soft-hold behavior.
- `TeslaAutoSpeedLimit`: default OFF; full restart required. ON permits automatic speed-wheel adjustment toward the vehicle DAS limit with extension CAN and alpha longitudinal; OFF removes automatic wheel output, not manual scrolling. Previously implicit activation now requires opting in. Active navigation/Carrot speed control still pauses it; see [automatic cruise set speed](tesla.md#automatic-cruise-speed).
- `DisableMinSteerSpeed` is vehicle-specific and relates to low-speed steering restrictions on SMDPS-equipped cars.

### Buttons and presets — 15 settings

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
### Vehicle steering — 37 top-level + 6 ONNX detail + 1 search-only setting

| Section | Parameters | Purpose |
|---|---|---|
| ONNX Lane and BSD | `ShareData`, `OnnxBsdEnabled`, `OnnxLaneThreshold`, `OnnxLaneIntervalMs`, `OnnxBsdThreshold`, `OnnxBsdSmoothingMs`, `OnnxBsdIntervalMs` | Lane-type detection plus separately controlled camera BSD and tuning |
| Centering | `PathOffset`, `CameraYawTrimDeg` | Path position and camera-yaw trim |
| Steering feel | `SteerActuatorDelay`, `LatSmoothSec`, `LatSuspendAngleDeg`, `CustomSR`, `SteerRatioRate` | Timing, smoothing, suspension angle, and steering ratio |
| [Jetlink phone model](jetlink.md) | `JetlinkJoinDriving` | Whether a ready phone model also takes over while driving straight (default 1) |
| [Lane change](lane-change.md) and automatic turn | `LaneChangeNeedTorque`, `LaneChangeDelay`, `LaneChangeBsd`, `AtcLaneChangeNoBsd`, `AtcLaneCount`, `AtcLaneChangeTime`, `AtcTurnPointShift`, `AtcGapSeek`, `LaneLineCheck`, `AutoTurnControl`, `AutoTurnControlRightLaneChange`, `AutoTurnControlSpeedTurn`, `AutoTurnControlTurnEnd`, `AutoTurnMapChange`, `UseHiPass`, `VehicleNaviRouteDrive`, `VehicleNaviAtcSeparateSettings`, `VehicleNaviAtcMode`, `VehicleNaviAtcTurnSpeed`, `VehicleNaviAtcHighwaySpeed`, `VehicleNaviAtcTurnEnd`, `VehicleNaviAtcMapChange`, `VehicleNaviAtcRightLaneChange`, `MapCarHeading`, `NavModelCommand` | Lane-change entry conditions, ATC behavior, and the navigation-model map reference |
| Lane mode | `LatMpcPathCost`, `LatMpcMotionCost`, `LatMpcAccelCost`, `LatMpcJerkCost`, `LatMpcSteeringRateCost`, `LatMpcInputOffset`, `UseLaneLineSpeed`, `UseLaneLineCurveSpeed`, `AdjustLaneOffset`, `LanelessCentering`, `LanelessCenteringAuto`, `LanelessCenteringLearned`, `JetlinkLaneChangeBoost`, `PocketLaneHold` | Lane-mode MPC weights and lane-line conditions, laneless lane centring |
| Advanced torque | `LateralTorqueCustom`, `LateralTorqueAccelFactor`, `LateralTorqueFriction`, `LateralTorqueKpV`, `LateralTorqueKiV`, `LateralTorqueKf`, `LateralTorqueKd` | Custom torque-control gains |
| Advanced torque, search only | `NNFF` | Neural-network feedforward for torque steering |
| Steering limits | `CustomSteerMax`, `CustomSteerDeltaUp`, `CustomSteerDeltaDown`, `CustomSteerDeltaUpLC`, `CustomSteerDeltaDownLC` | Maximum torque and torque-rate limits |

`ATC lane change without BSD` (`AtcLaneChangeNoBsd`) defaults to `0`. When automatic turn control (ATC) moves into an existing neighboring lane before a turn, it starts by itself only after that side's BSD has worked this drive. On a car without BSD, set `1` to start without a BSD check; the driver must then check the side and rear. See [the entry conditions](lane-change.md#atclanechangenobsd--atc-lane-change-without-bsd).

`Nav model map car heading` (`MapCarHeading`) defaults to `2`. The black-and-white route map navigation models such as N16 take is drawn at the position on the route, headed along the car's heading (`1`), and the route line is drawn only from 30 m behind to 260 m ahead with its first 10 m turned onto the car's heading (`2`). `0` is the original (position on the route, heading along the route 50 m behind and ahead). `3` (trial) is `2` with the car's heading taken from the IMU yaw, the GPS heading only anchoring it on straights: the GPS heading trails turns by about 1.3 s and is off by tens of degrees meanwhile (2026-12-15 drive, 14 junction turns). The current models were trained with `2`, so check turns on the road. The onroad map panel (`ShowNavMap`) turns with this IMU heading whatever the value.

Jetlink selects the `Nav model command input` (`NavModelCommand`) automatically for recognized models. Stock N16 uses the route map alone (`0`). Springbock NOO v8 gets the next maneuver and distance (`1`). P9 and P10b declare KR47 and receive NOO input (`2`). Switching models preserves the saved setting. Other navigation models and USB models use that setting, which defaults to `0`. Use `2` only for models trained with the route shape, current and next instructions, TMAP lanes and signals. The internal K-model Nav always gets its maneuver.

KR47 also supplies motion, lead and lane history from accepted frames. P10b refines a turn only while the current request matches the guidance. A steering override or cancellation stops this refinement until a new request. Base steering continues. While navigation or the recognizer is active, `nooInput` logs the original NOO vector and the effective mode at 5 Hz. Stop lines, crosswalks and line types from the recognizer are for logging. The KR47 input and steering trace are available in `nooAux.krNavigation` and `nooAux.krLateral`. See [map settings](carrot-web.md#navigation-map-and-destination-search-navigation).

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

`LanelessCentering` (Laneless: lane centring) keeps laneless driving but gently pulls the car toward the lane centre when the model holds to one side. The default `0` is off; `100` uses up to 0.15 m/s² of lateral acceleration on a straight and `200` up to 0.30 m/s², and in curves the limit grows with the bend of the road. It immediately corrects the offset between the model path and the lane centre about 2 s ahead, and removes the remaining car offset slowly over a few seconds. Within 5 cm of the centre it does nothing, and it never pushes the car further out when it is already wide of the centre in a curve. It never switches off at once when conditions get worse: as one line fades it keeps to the other and the lane width driven so far, and with neither it lets go over about 1.5 s, after which the model drives alone (at a junction without lines, for example). It weakens gradually from 36 to 28 km/h and from a 75 m to a 40 m radius, and lets go quickly when a lane change, turn, ATC or driver steering begins or the model's path leaves the lane. It never acts while lane mode is active.

`LanelessCenteringAuto` (lane centring: automatic strength) defaults to `1` (on). Centring passes some of the small movement of the lane lines and the path on to the wheel, and how much differs by more than two to one between cars and models. This measures the small shake (0.6–2 Hz) centring causes on this car and sets the strongest value between 50 and 100 % that keeps it within a fixed amount. It does nothing while `LanelessCentering` is `0`, and what it learns never exceeds `LanelessCentering`. When the car is more than 0.3 m off the centre, the strength moves from the learned value to the one set in `LanelessCentering`. `0` always uses the set strength as it is. The learned value is stored in `LanelessCenteringLearned` (`80` at first) and changes a little for every minute driven above 36 km/h on nearly straight road with both lines clear. After changing the model or the car, set it back to `80` to learn again.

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
- Strong renewed intervention yields quickly. Target steering angles and existing angle limits remain unchanged.

Force-sensor trends do not establish loss of hand contact or driver consent to handover. Existing `steeringPressed` and driver monitoring remain unchanged. Making this behavior standard does not establish the same steering feel on every vehicle.

### Speed and deceleration — 33 settings

| Section | Parameters | Purpose |
|---|---|---|
| [Speed cameras](speed-deceleration.md#speed-camera) | `AutoNaviSpeedCtrlMode`, `AutoNaviSpeedCtrlEnd`, `VehicleNaviSpeedCtrlEnd`, `AutoNaviRearCameraHoldDistance`, `AutoNaviSpeedDecelRate`, `AutoNaviSpeedSafetyFactor`, `GpsSpeedCalib`, `AutoNaviCountDownMode`, `VehicleNaviCanControl`, `VehicleNaviSchoolZoneControl`, `VehicleNaviDecelCancel`(`VehicleNaviDecelCancelBox`, `VehicleNaviDecelCancelMobileZone`, `VehicleNaviDecelCancelBump`, `VehicleNaviDecelCancelUnknown`, `VehicleNaviDecelCancelEarlyWarning`), `VehicleNaviSectionAvgControl`, `VehicleSpeedCameraControlMode`, `VehicleSpeedCameraDistanceTime` | Event types, rear-camera post-pass hold, stock camera distance matching and virtual distance, EV4 camera/bump support and average-speed validation status, PV5 warning-confirmed camera retention/cancellation and section speed caps, deceleration start, target speed, and slowing to the true speed learned from GPS |
| [Road speed limit](speed-deceleration.md#road-speed-limit) | `AutoRoadSpeedLimitOffset`, `AutoRoadSpeedAdjust`, `AutoRoadSpeedOnEngage`, `AutoSpeedUptoRoadSpeedLimit` | Desired-speed adjustment from the road limit; start speed when cruise engages |
| [Speed bumps](speed-deceleration.md#speed-bump) | `AutoNaviSpeedBumpTime`, `AutoNaviSpeedBumpSpeed`, `AutoNaviSpeedBumpEndDistance` | Completion time, crossing speed, and early-release distance |
| [Curves and turns](speed-deceleration.md#curve-turn) | `AutoCurveSpeedFactor`, `AutoCurveSpeedLowerLimit`, `AutoCurveSpeedTurnLowerLimit`, `TurnSpeedControlMode`, `MapTurnSpeedFactor`, `ApplyModelSpeed` | Curve slowing from curvature and distance, prompt recovery after confirmed easing, and route-turn speed |
| [Stock navigation curves and junctions](#vehicle-navi-curve) | `VehicleNaviCurveControl`, `VehicleNaviCurveMppControl`, `VehicleNaviRampCurveControl`, `VehicleNaviCurveSpeedFactor`, `VehicleNaviCurveCtrlEnd`, `VehicleNaviJunctionAssist` | Curve slowing from the CAN FD stock navigation curvature, exit-ramp curves, and an acceleration cap before forks and merges (trial, off by default) |
| [Traffic lights](speed-deceleration.md#traffic-light) | `TrafficLightDetectMode`, `PaddleSignalPriority`, `ModelVSignalDecel`, `TrafficStopDistanceAdjust` | Stop/go detection, light priority for paddle stops, stop-position adjustment, and automatic stopped-vehicle alignment |

`AutoNaviSpeedCtrlMode` is `0` off, `1` fixed speed cameras, `2` cameras plus speed bumps, or `3` those events plus mobile-camera events.

In Speed cameras, set separate completion times of 3–20 seconds for external apps (`AutoNaviSpeedCtrlEnd`) and stock navigation (`VehicleNaviSpeedCtrlEnd`). Active external safety alerts take priority. When none applies and stock camera control is eligible, the stock time applies even while the app continues to provide route guidance.

`VehicleSpeedCameraControlMode=2` treats a new accelerator press after vehicle-received camera deceleration has actually begun as a request to ignore the current event. It keeps the highest speed reached while accelerating as the floor until the event ends; an accelerator held from before deceleration began does not start the override.

`AutoNaviSpeedDecelRate` defaults to `120` (1.20 m/s²); a lower value begins slowing farther away. Updating the software does not change an existing saved value. `AutoNaviSpeedSafetyFactor` applies a percentage of the event limit as the target. Before tuning either value, confirm that the event type, limit, and remaining distance are being received correctly.

`TrafficLightDetectMode` is `0` off, `1` stop detection, or `2` stop and go detection. This is model-based assistance; the driver must always verify the signal.

`PaddleSignalPriority` (Paddle stop: light first) defaults to `1` (on). It only acts on a paddle stop request, such as the − paddle with `PaddleMode` `2`. On, the car stops at the stop line on a red even with a moving car ahead; until it sees the light it slows gently toward 30 km/h instead of stopping on the spot. A stopped car ahead is still followed. A pedal or the + paddle cancel releases it; once stopped it behaves like a normal red-light stop. `0` stops behind the lead car as before. Not yet verified on the road.

<a id="vehicle-navi-curve"></a>
`VehicleNaviCurveControl` (stock navigation curve slowing) slows before curves from the route curvature that the CAN FD stock navigation sends (0x094/0x4BA·0x4B7, ramps 0x098/0x4B0, forks 0x09A/0x4BF) when no external navigation is connected. The default `0` is off. It acts only on stock link classes motorway, IC or JC (1–3); the target speed is the external-navigation curve-table speed for the curve radius × `VehicleNaviCurveSpeedFactor` (default 100%, 50–300%), never below `AutoCurveSpeedLowerLimit`, and it holds until the end of the curve. `VehicleNaviCurveCtrlEnd` (default 3 s) is how many seconds before the curve point slowing must be done. `VehicleNaviCurveMppControl` (default on) also slows without route guidance (most probable path), and `VehicleNaviRampCurveControl` (default on) adds the exit-ramp curves when the stock turn-by-turn guidance points to that exit, or when only the blinker toward an exit within 600 m is on and the guidance points nowhere else; the ramp curves stay for 6 s and across the route reset after taking the exit. `VehicleNaviJunctionAssist` (default off) caps acceleration at 0.8 m/s² within 300 m of a fork or merge above 36 km/h while the accelerator is not pressed. Neither acts while external navigation is connected, and a curve route reset does not affect speed-camera or bump events. Trial feature, not yet verified on a car.

### Cruise and following gap — 33 settings overall, 30 on Hyundai/Kia/Genesis

| Section | Parameters | Purpose |
|---|---|---|
| [Driving mode](cruise-gap.md#driving-mode) | `MyDrivingMode`, `MyDrivingModeAuto` | Eco, safe, normal, high-speed modes and automatic selection |
| [Speed-based acceleration](cruise-gap.md#acceleration-table) | `CruiseMaxVals0` through `CruiseMaxVals6` | Maximum acceleration tendency by speed band |
| [Stopping and restarting](cruise-gap.md#stop-resume) | `StopDistanceCarrot`, `StoppingAccel`, `VEgoStopping`, `AChangeCostStarting` | Stop position, stop entry, and restart behavior |
| [Stop & go assist](#stop-go-assist) | `StopGoLongAssist`, `StopGoStopStrength`, `StopGoStartStrength` | Low-speed slowing and stopping behind a lead, and following a departing lead at once (trial, off by default) |
| [Lead follow refinements](#lead-follow-refine) | `LeadFollowRefine` | Re-entry and approach braking, queue gap, Safe-mode responsiveness (on by default) |
| [Longitudinal tuning](cruise-gap.md#longitudinal-tuning) | `LongTuningKpV`, `LongTuningKiV`, `LongTuningKf`, `LongActuatorDelay` | Ray EV Comma Pedal applies saved gains; other Hyundai/Kia/Genesis fix/hide `100/0/100`; Toyota/Lexus fix/hide `0/0/100`; VW MEB, including ID.4, applies saved gains |
| [Following gap](cruise-gap.md#following-gap) | `TFollowGap1` through `TFollowGap4`, `DynamicTFollowLC`, `SpeedTFFactor`, `TFollowDecelBoost` | Gap times, lane-change relief using selected leads, and deceleration margin (default 0%) |
| [Following responsiveness](cruise-gap.md#lead-response) | `LeadAccelResponse`, `LeadAccelResponseTF1`–`LeadAccelResponseTF4` | Lead-start, acceleration and approach response at every following-distance level |
| [Carrot cruise](cruise-gap.md#carrot-cruise) | `CarrotCruiseMode`, `ParallaxLaneAssist`, `CruiseEcoControl`, `CruiseCoastingPercent`, `CarrotCruiseDecel`, `CarrotCruiseAtcDecel` | Parallax modes 0–3 and highway lane centering, Economy control, coasting margin with a fixed entry reference (default 0%: existing control), and cruise deceleration limits |

`MyDrivingMode` is `1` eco, `2` safe, `3` normal, or `4` high speed. High-speed mode ignores traffic-light control and increases acceleration tendency, so read its behavior before selecting it.

Eco caps lead response at 2 and Safe at 3; Normal and High retain the selected value. Caps follow common/gap-specific selection and never raise lower choices or 0. Eco ×1.1 and Safe ×1.2 TF multipliers remain, with gradual release of mode allowance. Automatic selection uses Safe for stopping approaches and sustained slow following. Outside a stopping approach, lead acceleration above 1.0 m/s² for about 0.5 seconds restores Normal/Eco; otherwise, it requires three seconds of flow recovery or four seconds with no lead at 15 km/h or above.

`CruiseGapLevels` (Gap cycle levels) limits button cycling to 2 through the vehicle-supported maximum, which is the default. 2 uses TF1 and TF2; 3 uses TF1 through TF3. It applies on the next gap-button press and preserves unused TF and following responsiveness values. Applies with openpilot longitudinal control.

`TFollowGap1` through `TFollowGap4` are stored in hundredths of a second. Lower values reduce the time gap. Use `LeadAccelResponse` for acceleration response: levels 1–3 are gradual, 4 is quick, and 5 retains maximum response. Braking-onset distance is not separately remembered to enlarge the gap.

`LeadAccelResponse`: Adjusts how the car follows a lead vehicle as it starts or speeds up. Lower levels close the gap more gradually; higher levels follow more quickly. Level 0 turns off the acceleration boost, and level 5 is the most responsive test setting. See [Following responsiveness](cruise-gap.md#lead-response) for details. Extra-headroom hold conditions apply up to 1.2 times TF distance (speed × TF + stopping distance), ease progressively from 1.2 to 1.5 times, and no longer pause recovery at or above 1.5 times regardless of lead speed.

`SpeedTFFactor` applies a linear speed multiplier to the selected base TF: 10 is unchanged; 20 doubles it at 100 km/h. `LeadAccelResponseTF1`–`TF4` use the common response at -1 and a gap-specific response at 0–5. Levels 4–5 retain speed TF. The driving-screen bar shows the dynamically adjusted following target in metres.

Deceleration preview operates independently of the response level. During active control, remaining correction releases progressively when relative acceleration eases or the lead switches between radar and vision or disappears. Accelerator or brake intervention and longitudinal control exit clear it immediately.

`LongTuning*` and `LongActuatorDelay` are advanced settings that directly affect vehicles using openpilot longitudinal control. Identified Ray EV Comma Pedal configurations expose these gains and apply saved values to speed PID. Other Hyundai, Kia, and Genesis configurations fix `LongTuningKpV`, `LongTuningKiV`, and `LongTuningKf` at the safe `100/0/100` values and hide them from settings. Toyota/Lexus fix and hide common gains at `0/0/100` to avoid duplicate correction before their dedicated controller. Some parameters have no effect when stock ACC remains responsible for acceleration and braking.

<a id="stop-go-assist"></a>
`StopGoLongAssist` (stop & go longitudinal assist) defaults to `0` (off). `1` adds up to 0.3 s of following time when closing on a slower lead inside the gap (up to 45 km/h, fading out by 65 km/h), strengthens weak braking behind a stopped lead below 3 m/s to fit the stop distance (down to -1.5 m/s²), and on CAN FD cars requests -0.5 m/s² braking if the car moves again after a stop that SCC has not confirmed as held. `2` also starts at once, without waiting for the stop distance, when a radar lead pulls away within 3 s of standstill (more than 0.3 m/s faster, 0.1 m/s² accelerating and 2.5 m away), up to 1.2 m/s²; it never does so during a signal stop, red light or E2E stop. `3` also eases the deceleration below 2 m/s behind a stopped lead, so the car may stop a little closer (at least 2.5 m from the lead). `StopGoStopStrength` and `StopGoStartStrength` (0–10, default 5 = the values above) scale the stop assist (0.06–0.6 s extra gap, braking floor -0.7 to -2.5 m/s²) and the departure assist (0.4–2.2 m/s², within the planner acceleration cap); `0` turns that part off. It does not act with the accelerator or brake pressed, during soft hold or a lane change. Trial feature, not yet verified on a car.

<a id="lead-follow-refine"></a>

`LeadFollowRefine` (lead follow refinements) defaults to `1` (on); `0` returns all four behaviors below to how they were. It applies without a reboot. (1) Behind a slowing lead, the car brakes early, up to -0.35 m/s², for the first 0.3 s after cruise engages, and does not accelerate toward a slowing lead within 8 m just after the accelerator is released (Hyundai/Kia/Genesis, below 3 m/s). With auto cruise at `1` and below 3 m/s it may also engage cruise slightly earlier. (2) At 14–79 km/h, while still closing on a lead with too little gap, it adds up to 0.45 m/s² of braking (down to -1.8 m/s²). (3) When crawling in a queue for over 2 s on gap 1 with following responsiveness 5, it follows up to 0.5 m closer; the stop position does not change. (4) Safe mode keeps following responsiveness 4–5. It acts only in openpilot ACC behind a radar lead, not with stock cruise or while Parallax controls the speed.

`StoppingAccel` is adjustable again: default `-50`, range `-100 to -50`, step `10`. The stored value is multiplied by 0.01, with the same bounds enforced by control. Original stop-entry and braking behavior and vehicle-specific soft hold are restored; changes apply within about one second. See [Stopping and restarting](cruise-gap.md#stop-resume).

`VEgoStopping` has a range of `10–100` and a default of `50`; `10` means `0.10 m/s`. Previously stored values below `10` are automatically raised to `10`, and control enforces the same minimum during driving.

For Hyundai/Kia CANFD openpilot longitudinal control, aReqRaw and aReqValue become zero in the first StopReq frame, so this setting does not change transmitted acceleration while StopReq remains active. Automatic release/retry is removed.

## Vehicle and hardware

These settings describe the car, harness, and device hardware configuration. Do not enable them merely as a display experiment.

| Group | Parameters | Purpose |
|---|---|---|
| Hyundai/Kia | `HyundaiCameraSCC`, `IsLdwsCar`, `HapticFeedbackWhenSpeedCamera` | SCC connection, LDWS behavior, and speed-event haptics |
| CAN FD/HDA | `CanfdHDA2`, `HyundaiCanfdClusterDirectTx`, `CanfdDebug`, `HDPuse`, `CcncClusterDisplay`, `CcncTrafficBackground`, `CanfdBvmView`, `CanfdBvmAltTime`, `CanfdBvmReverse` | HDA2 selection, cluster direct send, lane-change auto blinker, CAN FD diagnostics, HDP, CCNC cluster display options, and the cluster blind-spot camera view |
| Radar | `EnableRadarTracks`, `RadarTrackFlip`, `EnableCornerRadar`, `CarrotRadarMode`, `CarrotRadarCutInSensitivity`, `RadarCutInLoadShed` | SCC/front radar (including supported Bosch passive reception), front-track orientation, corner radar, and Carrot Radar processing and cut-in sensitivity |
| Driver monitoring | `DriverMonitoringEnabled` (search only), `DriverMonitoringMode`, `CarrotVisionEnabled`, `CarrotVisionCamera`, `MuteDoor`, `MuteSeatbelt` | Driver monitoring and selected vehicle alerts |
| Vehicle assistance | `MaxAngleFrames`, `SpeedFromPCM` | Steering-angle frames and stock-SCC speed control |
| Device hardware | `CommaPedalEnabled`, `HardwareC3xLite`, `ObdBleDongle` | Comma Pedal permission for vehicles without ACC, C3X Lite hardware configuration, and OBD dongle (BLE) logging and display |

`CanfdBvmView` (cluster blind-spot camera) sends 0x400 (SVM_STATUS) at the stock 5 Hz on CAN FD cars to show a side camera in the cluster. `0` off (default, back to `0` after a reboot), `1` left, `2` right, `3` the stock view value 7, `4` alternate sides (`CanfdBvmAltTime`, 0.1 s units, default 1.0 s, at least 0.2 s), `11–16` send the stock values 1–6 as-is (1–3 left, 4–6 right). `CanfdBvmReverse` shows `1` left or `2` right first while in reverse. Panda passes only the values 1–7, and nothing is sent on an HDA2 harness where ECAN is bus 1. Some cars have a stock SVM sending the same ID, so set it back to `0` if the cluster shows anything odd or warns. The panda safety code changed, so the panda firmware is updated after this update.

> [!CAUTION]
> Incorrect `HyundaiCameraSCC`, `CanfdHDA2`, `EnableRadarTracks`, `CarrotRadarMode`, `CarrotRadarCutInSensitivity`, or `SpeedFromPCM` values can change vehicle identification, SCC, radar, or longitudinal behavior. Confirm the vehicle, model year, HDA generation, harness location, and whether stock ACC is retained.

`DriverMonitoringEnabled` defaults to ON and is available only through Carrot Web setting search. Search for the parameter name to find it. The OFF option is intended for an absent or failed DM camera; leaving the default ON unchanged is recommended. Turning it off stops normal-driving driver-monitoring alerts, monitoring-triggered force deceleration, and lockout, and may violate applicable laws or driving requirements depending on where and how the vehicle is used. Driver View keeps face preview with neutral enforcement. A Web OFF persists across drives and restarts until you manually turn the setting back ON. File and QR backups, restores and setting profiles exclude this value, so a backup from another device cannot turn monitoring off.

Regardless of gear or speed, including at standstill, three distinct physical CANCEL presses, each separated by a release, within three seconds turn monitoring off for the current ignition session without changing `DriverMonitoringEnabled`. Gear and speed changes do not reset the count. Automatic-control CANCEL echoes and BT CANCEL do not count. Any received non-CANCEL vehicle-button event, whether a press or release, resets the sequence. Invalid or stale state, an input-stream gap, or timeout also resets it; an indistinguishable stock-ACC speed-button echo may reset progress too. The next ignition-on or manager/device restart clears only the temporary off state, so monitoring resumes only if the saved setting is ON. `DriverMonitoringMode` and `CarrotVisionEnabled` remain unchanged.

`DriverMonitoringMode` applies while driver monitoring is on. It defaults to 0: stock comma camera monitoring criteria, or 15/30/45-second interaction monitoring when the camera is absent or failed. Mode 1 is for controlled experiments, with empty-road timing extensions and an interaction grace before camera warnings. A shared exception resets the usage restriction after one continuous second of valid Park, standstill and disengaged status. Mode changes apply live at roughly half-second intervals without rebooting. Switching preserves accumulated monitoring time, warning counts and lockout, and ends the previous interaction grace and forward-attention streak. See [driver monitoring and experimental-use conditions](driver-monitoring.md). `CarrotVisionEnabled` controls web road video independently. `DisableDM` remains migration-only; only its old value 2 video function is migrated once to `CarrotVisionEnabled`. Validated original `STEER_TOUCH_2AF` input on Hyundai/Kia/Genesis CAN-FD is supported without a vehicle-name whitelist, with held-contact and new-contact behavior depending on camera availability and mode.

See [Radar tracks and corner radar](radar.md) before changing radar modes.

**Cluster CAN Direct Send** (`HyundaiCanfdClusterDirectTx`) compares the original direct-send method on Hyundai/Kia/Genesis CAN-FD CameraSCC vehicles with intermittent cluster warnings. It defaults to OFF for every vehicle; enable it manually on an affected vehicle. Reboot the device after changing it. Updated Panda firmware supporting this setting is required. Resolution of vehicle warnings has not been validated.

`RadarCutInLoadShed` (off by default) is only for cars that show the "Communication Issue Between Processes" or "Low Communication Rate Between Processes" (radarState) take-over alarm in rain or traffic jams. When radar processing falls behind, radard does less cut-in work so that radarState keeps its rate; detecting a car that cuts in may be slightly late meanwhile. Leave it off on other cars.

### Indicator Control

Manual lane-change detection retains an established approach when valid width returns within 0.15s of the last valid observation. The output stage uses the detector’s lane-admission decision. [Detailed behavior](lane-change.md)

Settings > Vehicle & Hardware > Indicator Control contains Automatic Indication, Output Device and Lever Behavior. Automatic Indication contains `AutoBlinkerControl`, `ManualLaneChangeIndicator`, `ManualTurnIndicator`, `ModelDesireIndicator` and `ModelPathIndicator`. Output Device contains `CanfdBlinkerKick`, `CanfdBlinkerKickMode`, `CanfdBlinkerKickNoLever`, `CanfdBlinkerKickNoStock`, `CanfdBlinkerKickTest`, `CanfdBlinkerControl`, `CanfdBlinkerTest`, `ClassicCgwBlinker` and `ClassicCgwBlinkerTest`, `RoundaboutLaneChangeHold`, `TunnelLaneChangeHold`. Lever Behavior contains `BlinkerLatchedTurn` and `LaneChangeLeverWait`.

`RoundaboutLaneChangeHold` (on by default) and `TunnelLaneChangeHold` (off by default) hold lane changes on CAN FD cars with a CCNC cluster. For 20 s after the cluster shows a roundabout sign, and only below 60 km/h, a lane change starts only when the driver steers toward that side. `TunnelLaneChangeHold` applies the same rule in tunnels where the stock navigation announced no lane change; tunnels without enforcement are also held when that notice appears.

**Panda/SPAS Indicator Output** (`CanfdBlinkerKick`) transmits requests from the common indication policy through Panda. It supports camera-SCC CAN-FD with ECAN SPAS 0x165 (24 bytes), 0x16A (32 bytes) and stalk 0x3C1 or 0x417 (8 bytes each), without a model-name restriction. Manual lane changes, manual turns, model observations, navigation turns and voice lane changes use the existing common settings for starting, holding and ending indication. Physical lever input and stale inputs stop transmission. An ended request requires a new request to restart.

Panda/SPAS also supports the ECAN 0x417 (8-byte) lever input identified in Carnival logs. It selects one observed lever protocol at startup, preferring 0x3C1 when both are present. The selected input must have a valid checksum, fresh reception and an established neutral state; lamp status 0x413 is not a substitute for driver input. Restart after updating and verify physical indication on the vehicle.

`CanfdBlinkerKickMode` selects ECU-acknowledged transmission with 0 or the existing stock-frame piggyback fallback with 1. Enabling applies on the next onroad start and requires updated Panda firmware. Disabling applies immediately. Enabling Kick suspends USB2CAN/BT2CAN output and waits for outstanding commands and exclusive ownership. It disables `CanfdBlinkerControl` on the next onroad start.

In mode 1, a confirmed unanswered probe can be reused for 60 seconds from that probe while stock SPAS reception and output ownership remain healthy, avoiding another 0.4s reply wait on the next request. Interrupted reception, a new ECU reply, lost ownership, changed settings or expiry require another probe. Mode 0 still requires an ECU reply; stock-frame synchronization and driver cancellation remain.

Saved output and common indication settings are retained. `AutoBlinkerControl=0` disables automatic indication, so select the desired common features. Explicit Bluetooth indicator buttons produce a single tap in D. The independent hold/3/5/7-flash `CanfdBlinkerKickModelMode` setting is retired. Residual physical flashing after a SPAS request ends depends on the vehicle.

A valid explicit Bluetooth indicator tap enters ordinary lane-change admission once its matching physical lamp is on. Starting requires at least 30 km/h, active lateral control and the existing lane, blind-spot and steering-confirmation conditions. Model observation and automatic manual-turn indications do not become lane-change requests. Residual flashes after the request ends or the remote disconnects cannot start a new lane change.

With Panda/SPAS, a BT tap normally ends after three observed lamp on/off cycles. A same-direction lane change started by that request keeps its indicator through starting and finishing; an early completion still finishes three flashes. Lever input, invalid inputs and remote disconnection take priority; losing lateral control, cancellation or opposite steering during the change ends the output immediately. Missing or stuck lamp phase is bounded to four seconds, and a continuing lane-change state to fifteen seconds. Extending indication does not create a new lane-change request.

For manual lane changes and manual turns, Panda/SPAS delays normal completion until two seconds after the first transmission request. While transmission is preparing, normal completion can wait up to two seconds from observation start. Physical lever input, cruise cancellation, disabling the feature, opposite lamps and input or lane errors end the request immediately. Actual flash count requires vehicle verification.

Automatic lamp feedback is isolated from steering requests. During exclusive ownership, a verified new physical lever operation reaches normal lane-change admission even during feedback isolation and stops Kick output.

**Allow cars without a lever message (test)** (`CanfdBlinkerKickNoLever`) is a default-off test feature used together with `CanfdBlinkerKick`. From the next onroad start it enables the Kick only on camera-SCC CAN-FD cars whose ECAN has the stock SPAS `0x165` (24 bytes) and `0x16A` (32 bytes) but no `0x3C1` lever message (for example the Tucson HDA1). Cars with a `0x3C1` lever keep the existing conditions. Without a lever to check, it sends only after the own-lamp record and lamp isolation are confirmed, and stops at once when the hazards or the opposite lamp come on. A lever operation toward the same side cannot be told apart. The Panda firmware does not change. Check the lamp parked with a Bluetooth indicator button first, then test while driving.

**Allow cars without stock SPAS (test)** (`CanfdBlinkerKickNoStock`) is a default-off test feature used together with `CanfdBlinkerKick`. From the next onroad start it enables the Kick on camera-SCC CAN-FD cars whose ECAN has no stock SPAS `0x165`/`0x16A` at all (no parking ECU, for example the Niro Hybrid 2nd gen); turning it on switches `CanfdBlinkerControl` off. It sends directly at 50 Hz only while no stock SPAS is seen and ends every session with 0.3 s of direction 0. It checks the own-lamp record and lamp isolation instead of a lever signal. The Panda firmware does not change.

**Panda/SPAS indicator P test** (`CanfdBlinkerKickTest`): with the Kick on (after a restart), in P, not engaged and with the indicators off, `1` sends left and `2` right for 3 s through the same path as while driving, then it returns to `0`. A car with a lever needs it in neutral. If the exterior lamps flash, automatic indication while driving uses the same path. With `CanfdBlinkerKickMode` `0` nothing is sent on a car whose parking ECU does not answer; keep it at `1`. Hazards or leaving P stop it at once.

**Classic CAN indicator output (CGW1, test)** (`ClassicCgwBlinker`) is a default-off test feature for classic-CAN Hyundai/Kia only. When it is on, from the next onroad start Panda admits this output only on a classic-CAN car with the stock 8-byte CGW1 (`0x541`) on bus 0 and no pedal interceptor. CAN-FD cars and cars without the switch keep the previous Panda behavior. It sends the stock CGW1 frame with only the lever side and that side's lamp bit changed, flashing every 0.35 s, right behind the stock frame. Automatic indication follows `AutoBlinkerControl` and the other common settings (1: ATC turns, 2: turns and navigation lane changes). A real lever or hazard switch stops the output at once, and turning it off applies immediately. One request runs for about 30 s at most; a longer one pauses for 1 s and continues.

Results differ by car. With the same method the Palisade lit its exterior lamps and the K5 DL3 only its cluster and blind-spot display. Start with the **Classic CAN indicator P test** (`ClassicCgwBlinkerTest`): in P, not engaged, stock indicators off, it sends for 3 s, then returns to 0. 1 left / 2 right send CGW1 only, 3 left / 4 right CGW1 and `0x5B6` together, 5 left / 6 right `0x5B6` only. 3-6 are the K5 DL3 exterior lamp test: they start only on a car with a stock `0x5B6`, and Panda admits them only standing still and not engaged. Check from outside the car that the exterior lamps flash; if only the cluster lights, that value does not work on this car. Results are kept in the table in [Indicator adapters](indicator-adapters.md#classic-cgw1).

`CcncClusterDisplay` and `CcncTrafficBackground` (both default `0`) change the CCNC cluster frames that openpilot re-sends. This needs Hyundai/Kia/Genesis CAN-FD with camera SCC and openpilot longitudinal control (`HyundaiCameraSCC` 1 or 2), and the camera's 0x161 frame (0x162 for the HDP icon) must have been received. `0` turns off only that key's items; the [always-on changes](#always-on-changes) apply regardless. `CcncClusterDisplay=1` shows lane visibility, steering state, the target-gap ring, engage popups, selected openpilot alert texts and the HDP icon like the stock HDA2 display. `CcncTrafficBackground=1` turns the background red while a red light is detected and green for 2 s after it turns green.

With CAN-FD CameraSCC, openpilot longitudinal control and corner radar enabled, valid CAN, Drive, released brakes and speed above 10.8 km/h allow periodic requests to switch on stock SCC MAIN. This applies independently of AutoEngage and Carrot cruise engagement, and these requests stop once MAIN is on. SET and standstill-resume requests retain the existing Carrot cruise engagement requirement. With CAN-FD CameraSCC and openpilot longitudinal control, the OEM SCC MAIN state used for cluster display is tracked separately from Carrot engagement intent. Steering activation follows AutoEngage initialization and the existing driver-button settings.

With `HyundaiCameraSCC=0` and no camera-SCC configuration already applied to the vehicle, receiving `SCC_CONTROL` (CAN-FD) or `SCC12` (classic CAN) on the camera bus during the current onroad session adds **Enable CameraSCC** to the CAN error alert. This is bus2, or the corresponding camera bus with multiple Pandas. The hint uses reception history and does not establish the cause of every CAN error. It never changes the setting automatically; existing disengagement and engagement blocking remain active. Select the mode appropriate for the vehicle and wiring while stopped, then verify it in the next onroad session.

`SpeedFromPCM` defaults to `2` (curve/camera deceleration) and affects PCM speed selection and button spamming. With mode `3`, Toyota/Lexus use stock set speed without changing longitudinal-control mode. For `TOYOTA_RAV4_TSS2_2022` using PCM with direct longitudinal control, mode `0` also applies valid stock set-speed changes and cruise resume while preserving lower deceleration targets. See [button transmission details](buttons-presets.md#button-spam).

For dPath RadarD, `EnableRadarTracks=-2` is the vision-only experiment; `-1` always uses SCC without vision matching; `0` also always uses SCC; `1` matches front radar without SCC; `2` matches front radar plus low-speed SCC; and `3` uses SCC unconditionally after front-radar/vision matching fails. Matching modes use central vision at probability `0.40` or higher when matching fails. Modes `-1`, `0`, and `3` use vision only when SCC is absent. All SCC association ignores lateral position. SCC-only modes `-1` and `0` apply no additional dPath gate to vision fallback. Legacy Mando radar variants with 32 or 64 slots are handled automatically. A new stationary front lead requires vision or a matching corner detection; continuous front-radar observation alone cannot authorize it. When a separate measured moving target agrees with the visual position and speed, that vision cannot authorize or retain a different stationary reflection. Corner corroboration must match the selected stationary object itself. For a front candidate without corresponding corner corroboration, a vision-support interruption beyond the permitted brief hold resets both the pending object and its confirmation time before confirmation starts again. An already selected moving front can remain L1 within a bounded vision-uncertainty range while the same measured track stays physically continuous; a fixed 8 m difference alone no longer discards it. A new nearer match can replace it immediately, and gaps or physical jumps reset this allowance. A distant stopped front can qualify on a gentle curve through continuous measured radar history and repeated visual position agreement. Continuous corner position/speed evidence participates in that decision. Confirmed stationary fronts can bridge visual-range noise within distance and time limits while publishing radar distance and speed.

`RadarTrackFlip` offers `0: Normal` (default) and `1: Invert left/right`. It inverts both lateral position and lateral velocity of front radar tracks for lead selection and display, preserving SCC, corner radar and vision. There is no automatic inversion by vehicle model; use it only after confirming a left/right mismatch. Restart the vehicle or reboot the device to apply it at the next OnRoad start. See [radar left/right inversion](radar.md#radar-track-flip).

In versions supporting Bosch MRRevo14F reception, detecting the Bosch message group on a Bosch MRRevo14F candidate platform (vehicle-validated only on the Elantra AD) with `EnableRadarTracks=1`–`3` enables passive reception of tracks already being transmitted, skipping startup radar-activation UDS writes and SCC ECU communication disabling. `EnableRadarTracksResult` is not updated; check actual reception, CAN validity and radar errors. Separate blinker ECU communication-disable requests and periodic tester-present diagnostic keepalives still follow their existing conditions. Passive reception does not mean all vehicle control is disabled. See the [Bosch passive reception exception](radar.md#bosch-passive-reception).

In modes `EnableRadarTracks=1`–`3`, a confirmed departing front lead can receive bounded future headway relief in ACC when outward radar motion and a visual switch to a farther vehicle agree. See [predicted CUT-OUT behavior](radar.md).

`CarrotRadarMode` continuously tracks vehicles with the front and corner radars to detect cut-ins, then matches camera and radar information in a new way to select the vehicle ahead. On vehicles with neither corner-radar nor radar-track support, it behaves the same as the existing mode. It can change acceleration and braking, so enable it only on the same vehicle after completing validation. The value is latched when the next OnRoad session starts, so end the current drive and restart the vehicle or reboot the device after changing it. The previous `RadarMotionMode` value is migrated to the new name once on the first startup after updating.

`CarrotRadarCutInSensitivity` controls only Carrot Radar Mode CUT-IN detection: `0` disables it, `1` is insensitive, `3` is normal (default), and `5` is very sensitive; `2` and `4` are the intermediate levels. Levels `1` through `5` require `0.50`, `0.40`, `0.35`, `0.25`, and `0.20 s` of continuing measured motion evidence, while the physical future prediction remains fixed at 5.0 seconds. A front-radar track with at least 0.50 m of strongly one-way progress in its recent measured history may receive at most one 20 Hz radar-frame credit so timestamp quantization does not discard a completed dwell; small adjacent drift does not. It does not affect conventional radar mode or `EnableCornerRadar`. The value is read at the next OnRoad start, so restart the vehicle or reboot the device after changing it.

`CommaPedalEnabled` defaults to OFF. It permits the Comma Pedal longitudinal path on vehicles without ACC carrying the `CC_ONLY_CAR` flag when explicit vehicle configuration, device CAN reception, and the existing control and safety conditions are satisfied. It works only while the vehicle's **Cruise ready is off**; when Cruise ready is on, OEM cruise control takes priority and Comma Pedal control is unavailable. The shared protocol is reusable; the supplied DBC, tuning, and safety profile are for Kia Ray EV. Other vehicles require their own configuration and never inherit the Ray values automatically.

A saved change takes effect at the **next vehicle-parameter initialization**; it does not switch the running control path immediately. Comma Pedal operation on CarrotPilot has not yet been validated in a vehicle. Pedal firmware and voltage calibration are unchanged. See the [Comma Pedal diagnostic guide](../../comma_pedal.md) for the observations required at each stage.

`HardwareC3xLite` must remain off on standard C3 and C3X hardware. Enable it only on a C3X Lite, then reboot the device. The setting skips the unavailable amplifier so startup is not delayed by I2C retries, uses the GPIO buzzer for alerts, disables `micd`, `soundd`, and `loggerd`, and turns off `RecordAudio`. Normal route logging is unavailable while this hardware mode is enabled.

`ObdBleDongle` (OBD dongle (BLE) logging & tire display) is off by default. Turn it on only when a Bluetooth (BLE) ELM327 dongle is plugged into the car's OBD port. In Carrot Web, open Tools > Bluetooth connections, scan, and press ‘Use as OBD2 dongle’ on your dongle. While the car is on, the device then reads battery, motor and tire values from the dongle and writes them to the drive log (rlog). Tire pressure and temperature, and on EVs the battery voltage, power and temperature, show in the black column on the right of the C4 screen and on the Carrot Web drive view. While it is on, the phone app cannot connect to the dongle. The OBD diagnostic tool under Carrot Web Tools (OBD 진단기) shows live values and fault codes; it only reads and never clears fault codes. It does not change driving control. This has not been tested on a device or in a car yet.

<a id="display"></a>
## Display

Display contains 35 settings. External-HUD settings control the layout and output of separate display hardware.

`ClusterHud` (External HUD Display) switches a **direct USB HUD** on or off. A HUD connected to Jetson starts automatically even when this value is `0`, and normally turns its display off with ignition. Use the existing always-on `ClusterHudDebug` modes to keep it visible offroad. Brightness and layout settings also apply to the Jetson HUD.

ESP32-S3 Wi-Fi display support has been removed. Connect the USB display to Jetson. Supported receivers accept HUD, navigation and signal information over bounded USB transfers during inference; older receivers keep Wi-Fi until updated. Update through Git Pull and reboot both devices when the Jetson runtime changes.


The Jetson HUD shows the highest internal sensor temperature below `jetSON`, or in the upper-right corner in full-screen navigation/graph modes. If temperature data has not refreshed for three seconds, it shows `--°C`. A top-strip temperature warning starts 5°C below each sensor's configured thermal limit; reaching that limit shows an overheating warning. For example, a device configured to throttle at 99°C warns from 94°C. Check the fan and ventilation when warned. Vehicle driving alerts take precedence, and Jetson temperature remains separate from device temperature/memory statistics. This feature requires updated Jetson HUD software.

With `CarrotVisionEnabled` on, the external HUD and web camera view can be used together. Simultaneous video use may increase device load. See the [Carrot Web guide](carrot-web.md).

| Group | Parameters | Purpose |
|---|---|---|
| Information | `ShowDebugUI`, `ShowTpms`, `ShowDateTime`, `ShowDeviceState`, `ShowLaneInfo`, `ShowRadarInfo`, `ShowPlotMode` | Debug, tire, time, lane, and radar information, diagnostic plots |
| Path | `ShowPathMode`, `ShowPathColor`, `ShowPathColorCruiseOff`, `ShowPathModeLane`, `ShowPathColorLane` | Path shape and color by driving state |
| Brightness/on-road view | `ShowCustomBrightness`, `CarrotUiRenderer`, `CarrotWebMode`, `ScreenOn`, `ShowModelView`, `ShowCameraWithCluster` | Brightness, turning the C4 screen off, camera/model composition, and the on-device camera while the external HUD is connected |
| External HUD | `ClusterHud`, `ClusterHudBrightness`, `ClusterHudOrientation`, and related `ClusterHud*` settings | Supported TURZX HUD layout, live brightness, screen rotation, camera, radar, and encoder options |

For RAV4 2022 with the ARS display stream, `ShowRadarInfo=3` on the standard device
driving screen also shows adjacent-lane objects separately from control leads. Modes 1/2
and other receivers retain their behavior. A marker does not mean braking-target selection
or Toyota corner-radar support. See the [display conditions](radar.md).

USB external HUD output is fixed at **10 FPS**; while the eGPU is active, rendering, encoding, and USB output switch to **5 FPS**. Changes to eGPU activity apply automatically; changing the H.264 encoder rate restarts the HUD. `ClusterNaviMapFps` remains a separate setting for Android map input.

Onroad, the main UI uses CPU 6 and the external HUD uses CPU 7 with low-priority normal scheduling (nice 19). Offroad, both return to CPUs 0–3 so CPUs 4–7 can enter power save; always-on debug output follows the same rule. FPS selection, CPU selection, and realtime priority settings have been removed, and previously stored values are ignored. Actual refresh rates may fall below the output cap under load.

`CarrotUiRenderer` (Onroad Graphics) selects what draws the driving view: `1` (default) is the new Modern view and `0` the Legacy view. It applies after a reboot. Settings, home and the Carrot Web QR page are the same with either value. If Modern cannot start, that boot uses Legacy; after three failed boots in a row, or two device power losses while it was drawing, Legacy stays in use. Saving the setting again retries. The driving-view map (`ShowNavMap`) exists only in Legacy, so turning the map on uses Legacy whatever this value is. The reason is in the `onroad renderer` log lines.

`CarrotWebMode` (Carrot Web Version) selects the web served at `http://device-address:7000`: `1` (default) is the new Carrot Web and `0` the previous one. It applies after a reboot at the same address. The previous web starts if the new one cannot. AR overlays exist only in the previous web.

`ShowNavMap` shows a Mapbox map at the right of the driving view, heading up: `0` off, `1` minimap (navigation night map), `2` satellite map, with the route drawn in blue when there is one. It needs a Mapbox Public key. mapsd downloads the tiles and keeps them on the device for 30 days (up to 256 MB); the screen decodes a tile only when it comes into view and moves and rotates it on the GPU.

`ShowPlotMode` selects an on-road diagnostic graph; `0` turns it off. Modes `4` and `5` both use the primary lead vehicle (`radarState.leadOne`), and the mici device display also updates these graphs when the lead message values change.

| Color | `4`: Lead acceleration/relative speed | `5`: Lead acceleration/jerk |
|---|---|---|
| Yellow | First planned ego acceleration `longitudinalPlan.accels[0]` (m/s²) | Actual ego acceleration `carState.aEgo` (m/s²) |
| Green | Estimated lead acceleration `leadOne.aLeadK` (m/s²) | Lead acceleration `leadOne.aLead` (m/s²) |
| Orange | Relative lead speed `leadOne.vRel` (m/s) | Rate of change of lead acceleration `leadOne.jLead` (m/s³) |

Negative relative speed means the gap is closing; positive relative speed means it is opening. Lead values display as zero when no lead is detected, and this setting changes only the diagnostic display, with no effect on vehicle control.

`ShowCameraWithCluster=0` keeps the existing default: while the external HUD is connected, the on-device camera is hidden. Set it to `1` to show the on-device camera video.

`ScreenOn` (Screen On) is on by default. Turning it off switches the C4 screen and backlight off, both offroad and while driving. A touch wakes the screen for 5 seconds, and it stays on while an onroad alert is shown. Alert sounds and driving functions keep working. Turning it back on brings the screen back within about 5 seconds. It has no effect on C3/C3X.

`ShowModelView` (Driving Screen Layout) selects the C4 view: `0` camera + lanes/path, `1` camera only, `2` lanes/path on a black background, or `3` hide both. Lane/path graphics include lead-vehicle markers. It applies at every brightness setting, including automatic and 100%, with no additional wait after entering driving mode. Changes while driving appear within about five seconds without rebooting. Speed, alerts, and driver status stay visible; camera capture, driving decisions, and vehicle control are unchanged. This setting does not apply to C3/C3X. While an external HUD is connected, `ShowCameraWithCluster=0` hides both the on-device camera and lane/path graphics regardless of this choice.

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
- `8` shows the Tesla WorldView screen, placing speed, gear, power/regen bar, and WorldView status on the left, the 3D WorldView road, overhead signal gantry, stop bar, and predicted path in the center, and the unified navigation card on the right.

### WorldView Test (NOO)

All settings under `Driving > Steering > WorldView Test (NOO)` default to `0` (off) and are opt-in experimental controls:

- `WorldViewDirectControl` (default `0`): when `0`, WorldView only logs diagnostics and does not actuate the vehicle or download the offline map bundle. When `1`, experimental WorldView lateral, longitudinal, and flashing-red control plus automatic Korean official map download (281 MB) are enabled.
- `WorldViewAllowNoBsd` (default `0`): when `WorldViewDirectControl=1`, allows WorldView automatic lane changes on vehicles without blind-spot detection (BSD); the driver must verify mirrors directly.
- `WorldViewAllowCoarseTurn` (default `0`): when `WorldViewDirectControl=1`, allows WorldView lateral and turn control while map alignment is `COARSE` instead of `LOCKED`.

`ClusterHudScreenMode=5` shows a live driving report in the information panel. In default screen mode (`0`), the same report is shown automatically while no live navigation is being received, and the navigation panel returns when reception starts. The report background, cards, outlines, primary text, secondary text, and unavailable-value colors follow the active `ClusterHudTheme`, including Auto, Dark, and Light modes. Its large card summarizes driving time, distance, average and maximum speed, the automated-driving ratio, maximum acceleration/deceleration, and hard acceleration/braking/corner counts. The small card presents CPU load, temperature, memory, and disk use as a 2×2 set of circular gauges. Its lower target plots the stored device pitch (P) vertically and yaw (Y) horizontally relative to the calibrated center while retaining the numeric angles. The driving area retains the branch, network address, and frame-rate status; the core-usage text is omitted when it would overlap the report. In road-camera view, detected vehicles are enclosed by transparent rounded frames whose border retains the existing detection color; ungrouped radar detections use smaller transparent rounded markers in their source color. Vehicle frames use one lightweight outline, and frames that would be partially projected at the screen edge or stretched by a noisy radar heading are omitted.

The external HUD follows the device `LanguageSetting` and updates driving-report, driving-mode, and navigation status labels live in Korean (`ko`) or English (`en`). Other language values, including Chinese, fall back to English. With `IsMetric` enabled, vehicle/cruise/limit speeds, navigation, radar labels, and the driving report use `km/h`, `m`, and `km`; with it disabled they are converted to `mph`, `ft`, and `mi`. Acceleration and temperature remain `m/s²` and `°C`. Both settings are polled about once per second and do not require a HUD restart.

The enlarged driving-mode text beside the speed display has no background or border and remains above the final speed digit. Its text is green for Efficiency, orange for Safety, white for Normal, and red for High Speed. The gear badge also has a transparent center, retaining only its letter and outline. The upper-left steering/LFA, Wi-Fi, and clock row keeps extra outer and inter-icon spacing, and the speed-limit sign is offset slightly left.

`ClusterHudTheme=1` (Dark) renders the normal HUD's empty background in the same pure black used behind maps and while navigation is disconnected. Auto (`0`) uses the same dark palette from 18:00 to 06:00. The road, gauges, and regular information panels retain distinct dark shades for separation and readability.

On Hyundai/Kia CAN-FD hybrids, the external HUD's green `EV` indicator is enabled only when ECAN `0xFA` and `0x230` are both present with DLC32. It decodes the four-bit hybrid power-flow mode in `0x230` and shows `EV` for the observed motor/regen modes 1, 2, and 6. The normal HUD shows it between vehicle speed and cruise-set speed; full navigation intentionally omits it. The indicator remains hidden for other mode values and when the capability or sample is missing, invalid, or stale.

The normal external HUD also shows the current driving mode beside the traffic-state dot above vehicle speed. `MyDrivingMode` value `1` is a green Eco badge, `2` an orange Safe badge, `3` a white Normal badge, and `4` a red High badge. The badge is hidden for an unavailable, invalid, or stale `longitudinalPlan` and for values outside that range; full navigation omits it. The adjacent red or green dot is an independent model traffic-state indicator, not a driving-mode state.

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
| Network and map | `ShowNavMap` | Driving-view map and Mapbox key registration |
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

`NooSignalStop` defaults to `1`. It only acts with a model that has the NOO auxiliary outputs (`noo_aux`): the model's traffic light colour and stop line distance stop the car 2 m before the line. A red needs probability 0.9, a stop line three consistent sightings (dead-reckoned with the car speed while unseen, dropped after 40 m without a sighting; once within 20 m it is kept until passed, not replaced by the line across the junction), and since the model distance is a few metres noisy the newest distance is used as is. Red for 0.2 s and 4 frames with the line within 80 m and stoppable within 3 m/s² starts it (too close is not started); green for 0.5 s releases it. The gas releases that light only: a red is taken again after 3 s without one, a confirmed green, or driving past that stop line and at least 30 m (an unprotected left is one press). The brake is not a release. A light lost for 2 s while moving releases it; standing at the line the stop holds until green or the gas. A stop the driver made with the brake also ends by itself when cruise is on and `TrafficLightDetectMode` is `0`: a red confirmed while standing there, then green for 0.5 s, and the driving model plans to go as well (its plan ends at 5 m/s or more; reason `green_start`); the green light alert sounds with it. The current models can read a red lit together with a left arrow as green and start straight on (5 of 21 recorded stops), so be ready to brake at such lights; the same holds for the green release of a stop NOO made itself. With `NooLightVision` on and a light recognizer result at hand, the recognizer's colour is used instead of the model's (below). During a soft hold, with a blinker the route does not explain, or with a right turn guided, the gas pedal starts the car as before. Turn guidance is used only when its point is at this stop line's intersection (-10 to 50 m past the line, or within 60 m with no line): a left turn or U-turn counts a red with the left arrow as green and a straight green without it as red; a right turn ignores the light. Teslas keep their CAN stop line. Model values are logged as `nooAux`, decisions as `nooStop` (reasons `stopping`, `holding`, `green_released`, `driver_released`, `too_late`, `signal_lost`, ...). Experimental, not yet verified on the road.

`NooLightVision` defaults to `1`. When on, the traffic light colour `NooSignalStop` uses comes from a separate light recognizer instead of the NOO model outputs (needs the Jetlink App). Every 0.4 s xiaoge sends the top of the road camera (58 % of its rows) and a top band of the wide camera to the App, which runs a small traffic light detector and a colour classifier (red, yellow, green, left arrow); the largest light nearest the centre is my light. Another light about as big in another colour makes it unsure and no colour is used, and a red counts only when seen twice in a row. Scored on the training PC over 1,216 recorded segments (about 20 hours, 174 light approaches) against the current model's light: comfortable stops 49 → 75 %, starts within 2 s of green 49 → 82 %, false stops 2 → 0, red with a left arrow read as green 5/21 → 0/21. A result older than 1 s (no App, App busy or hot) falls back to the NOO model's light. The App gets two camera bands (about 1.4 MB each) and one small classification every 0.4 s. Logged as `nooAux` `lightSource` (1 = recognizer), `visionLight` and `visionAge`, and `light` in xiaoge's message (`customReservedRawData0`). Experimental, not yet verified on the road.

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

The map is generated onroad with usable position and guidance. USB screen mode `ClusterHudScreenMode=7` displays the same image beside the driving view, on the right. N16 Nav uses navigation inputs on both eGPU and Jetson. Flip Flop, Light speed and Light speed 2 do not support NOO; the internal model (CD210, Cheddar, POPv2, North Dakota, DTR6, Scarab or K-model Nav, chosen in Carrot Web) and the driver-monitoring model are independent. Of the internal models only K-model Nav uses navigation inputs, without an external device. Mapbox search, directions and tiles require network access and a suitable account/key. Search requests use Permanent Geocoding so selected destinations can be saved. See [design and validation limits](../../nav_model_integration_20261012.md).
# Lead brake lamp observation (trial)

The `dev-md` candidate can forward saved Wi-Fi profiles privately to a compatible host during preparation. Passwords do not enter status files or logs. Host preparation and verified legacy-model transfer run offroad and stop on cable loss.

This is display/logging only, with no braking, stop or departure command.
The new Params key requires the normal build after updating. The current road
camera supplies 20fps. Reduced processing overhead does not establish sustained
20Hz detection; this change does not promise 20Hz or 50Hz detection.

## Automatic turn signals (supported vehicles)

`AutoBlinkerControl` — Settings > Vehicle & Hardware > Indicator Control > Automatic Indication. Default: 0. External output uses the existing supported USB2CAN/B1 profiles. Supported vehicles can also select Panda/SPAS output. Cruise CANCEL stops automatic indicator requests and releases an automatic hold. Parking maneuvers no longer trigger an indication until SET/RES or +/− clears the cruise cancel state. The stock lever and explicit Bluetooth indicator buttons remain available.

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

A right manual lane-change signal cannot start if any of three estimated gaps from the right lane line to the road edge is missing or below 2.5 m. The detector checks again during a continuing approach. This check does not end an active signal or apply to manual right turns. The 5km/h minimum, driver intent, measured boundary approach, valid lane width, continuity and recent target-line confidence remain required. It never requests automatic steering. After a boundary attempt ends within two seconds, an independently confirmed same-side manual turn can create a new request; a fresh opposite boundary approach can rearm after one continuous dark second. Driver lever, opposite lamps, invalid inputs and cancellation retain priority; steering-feedback isolation remains. Left signals can still activate at a centerline and right signals at a wide shoulder. Underestimated clearance may delay or suppress a signal even if a lane exists.

During an existing manual indication, a boundary observed within 0.5m in the last 0.25s can bridge up to 0.25s of retreat. A confirmed paired lane reassignment on Panda/SPAS uses the existing two-second minimum from first submission, with rearm measured from the confirmed crossing. Opposite driver steering, stalk intervention and invalid inputs still cancel immediately. When an uncertain target boundary retreats but the opposite boundary and driver steering support continued approach, stable lane geometry must return within three seconds. Opposite driver steering and invalid inputs still cancel.

The manual lane-change indicator can request again after at least three seconds, one continuous second of lamp extinction and fresh steering/approach conditions. Automatic-steering feedback isolation remains at least 12 seconds.

An ATC recovery attempt has a new four-second activation deadline. It does not extend the five-minute maximum measured from the original request.

`ModelDesireIndicator` and `ModelPathIndicator` are separate default-off indication-only options. See [lane changes](lane-change.md) for TBT distance holding and each feature’s start/end conditions.

Manual indication projects 0.3s of measured boundary approach, advancing the centre-to-boundary threshold by at most 0.3m. Existing speed, centre-line and road-edge gates remain.

After confirmed turn entry, the TBT indicator ends its hold as the wheel returns within ±20 degrees while moving, without waiting for the remaining 30m. Pre-turn traffic-light waits remain held; see [lane changes](lane-change.md) for the entry conditions.

The ATC right lane-change distance uses 0m for off and 50m steps up to 500m. The former ON setting migrates to 250m at restart.
