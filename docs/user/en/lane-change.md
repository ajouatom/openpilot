# Understanding Lane Changes

ATC can use Mapbox routes and turn instructions together with Waze speed limits and camera alerts. A connected Carrot navigator takes priority for speed and route guidance. If Mapbox instructions become unavailable, their ATC turn guidance is cleared while Waze speed information remains available.

[한국어](../ko/lane-change.md)

[View the Wiki guide](https://github.com/ajouatom/openpilot/wiki/Guide-Lane-Change)

> [!IMPORTANT]
> A turn signal tells other road users what you intend to do, but it is also a **lane-change request** to openpilot. Check the mirrors and blind spot and select a safe gap before signaling. If you signal first and check later, the maneuver may begin immediately depending on your settings.

## Manual lane-change indicator (trial)

Cruise CANCEL stops automatic indicator requests and releases an automatic hold. Parking maneuvers no longer trigger an indication until SET/RES or +/− clears the cruise cancel state. The stock lever and explicit Bluetooth indicator buttons remain available. On the IONIQ 5 PE, `CanfdBlinkerKick` still lights the lamp when you cross a lane line by hand.

A valid explicit Bluetooth indicator tap enters ordinary lane-change admission once its matching physical lamp is on. Starting requires at least 30 km/h, active lateral control and the existing lane, blind-spot and steering-confirmation conditions. Model observation and automatic manual-turn indications do not become lane-change requests. Residual flashes after the request ends or the remote disconnects cannot start a new lane change.

With Panda/SPAS, a BT tap normally ends after three observed lamp on/off cycles. A same-direction lane change started by that request keeps its indicator through starting and finishing; an early completion still finishes three flashes. Lever input, invalid inputs and remote disconnection take priority; losing lateral control, cancellation or opposite steering during the change ends the output immediately. Missing or stuck lamp phase is bounded to four seconds, and a continuing lane-change state to fifteen seconds. Extending indication does not create a new lane-change request.

`ManualLaneChangeIndicator` is a separate option, OFF by default, that works only with an external indicator device (USB2CAN, BLE) and AutoBlinkerControl 1 or 2 (off when SPAS or the Kick is on). At 5km/h or above, same-direction steering is confirmed for 0.15s. Release or brief countersteer does not erase continued boundary approach: recent intent is retained for up to 1.5s. Approach stopping for over 0.3s, retreat exceeding 0.15m for 0.15s or a four-second episode limit cancels tracking. A right request requires at least 2.5 m between the right lane line and the road edge at all three sampled points. Left requests ignore centerline classification.

This feature's lamp feedback does not request an automatic lane change or turn. The driver steers the maneuver. Detection works during ATC preparation, but an executing automatic lane change or another indicator request takes precedence. Episode admission requires target-line confidence of at least 10% within the preceding second; continuous geometry/intent tracking lasts at most four seconds. Inconsistent boundary jumps and invalid inputs block new requests. A request then tracks completion or return for at most 12 seconds. Except for the short-attempt recovery described below, another request requires at least three seconds since the previous hold ended, one continuous second with the lamps off, and fresh driver steering/boundary approach conditions. It does not repeat automatically every three seconds. Owned lamp feedback and synthesized lever counts remain excluded from automatic steering for at least 12 seconds after the latest hold and until extinction is confirmed. A quick opposite request preserves protection for the previous direction too.

Switching OFF may leave an already requested OEM one-touch sequence flashing; its steering-request exclusion remains until extinction is confirmed. Physical lamps and real manual-crossing detection rates have not yet been validated. This option does not assess lane-change safety or replace use of the turn-signal lever.


Measured boundary approach projects 0.3 seconds ahead to request indication earlier. The centre-to-boundary distance threshold advances from 0.9m to at most 1.2m; at least 0.15m of actual approach, driver intent and consistent movement of both boundaries remain required.

Manual/model indication distinguishes its short one-touch echo only with matching request time, direction and stalk counters. Opposite input, a latched lever or receiver-detected driver intervention cancels. Lamp feedback preceding the completed-send response is remembered briefly; holding still requires the matching response. Same-direction physical input during the brief transmission interval cannot be uniquely distinguished from these fields alone.


Boundary retreat must persist for 0.15s to cancel tracking, and new indications pause during retreat. Recent steering intent and paired boundary movement with consistent lane width permit bounded position changes during approach.

With a continuous target boundary and recent driver intent, a brief jump of the opposite boundary can wait up to 0.15s for valid samples. New indication pauses during the gap and requires consistent movement of both boundaries afterward.

An invalid lane width pauses new approach admission. An established approach can continue when valid geometry returns within 0.15s of its last valid sample. Lane admission for a manual crossing is decided by the detector. The output stage checks request freshness, vehicle state and driver cancellation.

During an existing manual indication, a boundary observed within 0.5m in the last 0.25s can bridge up to 0.25s of retreat. A confirmed paired lane reassignment on Panda/SPAS uses the existing two-second minimum from first submission, with rearm measured from the confirmed crossing. Opposite driver steering, stalk intervention and invalid inputs still cancel immediately. When an uncertain target boundary retreats but the opposite boundary and driver steering support continued approach, stable lane geometry must return within three seconds. Opposite driver steering and invalid inputs still cancel.

A right manual lane-change signal cannot start if any of three estimated gaps from the right lane line to the road edge is missing or below 2.5 m. The detector checks again during a continuing approach. This check does not end an active signal or apply to manual right turns. The 5km/h minimum, driver intent, measured boundary approach, valid lane width, continuity and recent target-line confidence remain required. It never requests automatic steering. After a boundary attempt ends within two seconds, an independently confirmed same-side manual turn can create a new request; a fresh opposite boundary approach can rearm after one continuous dark second. Driver lever, opposite lamps, invalid inputs and cancellation retain priority; steering-feedback isolation remains. Left signals can still activate at a centerline and right signals at a wide shoulder. Underestimated clearance may delay or suppress a signal even if a lane exists.

## Manual turn indicator (trial)

`ManualTurnIndicator` is a separate option under this branch's own [Joongyu Lab](settings.md#joongyu-lab) > Turnlight Settings > [CAN-FD] External device Jetson·B1 menu, OFF by default. It works only with an external indicator device (USB2CAN, BLE) and `AutoBlinkerControl=1·2` (off when SPAS or the Kick is on). Driver observation operates independently of ATC, navigation and lateral-control activation. Its lamp feedback receives automatic-steering request isolation.

After a boundary indication ends within two seconds through return or lane reassignment, a same-direction manual turn can be independently confirmed. Same-direction steering at that end and fresh turn angle-growth and yaw conditions within three seconds at 10km/h or above are required. Driver lever, cancellation and invalid inputs block recovery.

Admission uses 5–60km/h, 0.15s of same-direction driver torque and up to 0.8s of remembered intent. The wheel must reach 42 degrees and increase by at least 22 degrees from intent onset. Same-direction vehicle rotation must reach 3 degrees/s and accumulate 1.5 degrees, followed by 0.10s confirmation. Each intent is tracked for at most four seconds. Recognized curved lane geometry agreeing with measured rotation suppresses admission.

After a request, moving wheel return within ±15 degrees and rotation at most 3 degrees/s for 0.3s completes the indication. Opposite driver torque with the wheel crossing zero cancels it. A stop retains the hold, with a total 30s limit. Disabling the option, stale inputs, physical stalk intervention, opposite lamps or an executing lane change also ends the request. A subsequent manual turn requires two seconds since the previous automatic indication last renewed its hold and one second with both lamps continuously off. The intervals run concurrently. After opposite steering ends a manual turn, the next opposite turn can retain recent steering evidence at 10km/h or above. Only the last 0.25s before rearm bridges the angle reference; the existing two-second wait, one continuous dark second and current same-direction steering remain required. Retained intent expires after three seconds without resetting ordinary fresh-steering detection.

The comma display labels the source as a manual driver turn. Existing USB HUD bundles receive the compatible driver-boundary category with the turning reason. Parking aisles, ramps and parking entry can also trigger. Unmarked bends and evasive movements can produce false indications. Recorded-input replay and physical lamp validation require separate evaluation. Apply with Git Pull and a full comma restart. Physical vehicle validation remains pending.

When same-direction manual-turn conditions are met during a manual lane indication, the existing request continues under turn completion tracking.

Lane-position jumps at junctions do not reset manual turns established through driver torque, increasing steering angle and measured rotation. An owned indication survives small negative speed-estimator noise around zero while standstill is confirmed in Drive.

If a turn was confirmed while rearm blocked indication and the wheel reached its peak, continuing same-direction driver torque and yaw can bridge up to 0.3s and 5 degrees of unwind from that peak. Existing rearm waits remain; renewed angle growth after admission uses ordinary detection. Released or opposite torque and a road-curve classification clear this peak memory.

## Model indication (trial)

`ModelDesireIndicator` and `ModelPathIndicator` are separate default-off options that work only with an external indicator device (USB2CAN, BLE) and `AutoBlinkerControl=1` or `2` (off when SPAS or the Kick is on). Initiation requires active lateral control. Their lamp feedback is not reused as a new automatic steering request. At 30 km/h or above, the two nearest model forecasts can also trigger an indication when both predict the same lane change with at least 65% probability and both measured lane boundaries show the vehicle approaching that side. A forecast alone does not light the indicator or request steering. After forecast-based initiation, widening lane lines at a fork do not end the hold while the model and measured motion still indicate the same direction. Fading or opposite intent ends the fork hold; cruise CANCEL releases it immediately.

- Model desire: repeatedly confirms a turn/lane-change probability of at least 50%, dominant over straight and opposite predictions. Turns require 10km/h; lane changes require 30km/h.
- Model path: at 30km/h or above, compares the 1–3 second prediction with curved boundaries at identical forward positions. Requires target-line confidence of at least 10%, continued crossing, agreeing control curvature and at least four observations spanning 0.2 seconds within 0.4 seconds. Boundary jumps, left centre lines and nearby right road edges block initiation.

Same-direction origins share a continuing signal. Alignment after crossing, return before crossing, driver intervention, invalid inputs or a bounded timeout ends the hold request. Ending a request does not guarantee immediate extinction of OEM one-touch flashing. Recorded-input replay is not physical lamp or road validation.

Model-turn indication also requires at least 15 degrees of same-direction steering and 3 degrees/s of measured rotation. While moving, a turn probability below 30% and wheel return within ±10 degrees for 0.4s end the hold.

Initiation from current lane-change probability also requires both measured boundaries to move at least 0.15m toward that crossing over 0.30–0.55s, with the target boundary within 1.5m. This suppresses indications from small line fluctuations and lingering model probability.

## TBT turn indication

The distance recorded at audioTurn and subsequent wheel-speed integration track through 30m past the turn. Once selected-side steering has exceeded 30 degrees and measured heading has rotated at least 20 degrees, returning the wheel within ±20 degrees while moving at least 1km/h ends the hold immediately, regardless of remaining distance. A straight wheel during approach or a pre-turn stop does not complete a turn. Distance remains a fallback, allowing at most another 30m during continued turning and a 300-second overall limit.

A fresh audioTurn cue for a nearby next turn is handed over when the current turn completes. Same-direction continuation keeps the existing request without another tap; an opposite turn switches after completion. Ending the hold request does not guarantee immediate extinction of the OEM lamp.

After steering at least 30 degrees toward the selected turn, opposite driver torque taking the wheel across zero into the opposite direction immediately cancels it. A left turn cancels at a negative angle and a right turn at a positive angle. Navigation cancellation/off-route status, invalid vehicle inputs and interrupted distance tracking cancel the hold request.

## The key point

After a lane change starts, its path, lateral motion, and steering shape are led by the predicted path generated by the comma driving model. The controller follows that path within the vehicle's steering limits. carrotpilot therefore has **no normal lane-change-specific setting that directly commands a target steering angle, lateral speed, or completion time.**

carrotpilot mainly decides **when to send the lane-change request to the model**, not the shape of the maneuver. Its entry gates use the turn signal, configured delay, driver steering-torque confirmation, lane-marking type, the vehicle BSD signal, and available side-radar information.

These gates are aids, not a replacement for the driver's safety judgment. openpilot does not use a rear-facing camera feed to observe traffic behind the vehicle, and BSD and side-object coverage vary by vehicle, installation, and conditions. The driver is always responsible for judging the distance and closing speed of traffic behind in the target lane.

## Who decides what?

When an explicit left or right turn is within 40 m, a pending automatic lane change waits for the turn conditions. Steering toward that side still starts the change. Lane changes already underway and driver lever requests keep their existing behavior. Fork guidance is unaffected.

The `AutoTurnControlRightLaneChange` distance under ATC details defaults to 0m (off), with 50m steps up to 2000m. Fresh navigation explicitly identifying a motorway/expressway uses the selected distance; other roads, unknown road class or expired information use the smaller of the setting and 500m. Selecting 2000m therefore gives 500m on local roads and 2000m on highways. Lane count alone does not identify a highway, and existing stored values are preserved. The former ON setting migrates to 250m at restart and OFF stays at 0m. It adds to `AutoTurnControl=1` or `2`. It is a TBT right-indicator trigger for the protocol-matched USB2CAN, BLE or Panda/SPAS setup. It checks **10km/h or above AND within the configured distance of the right turn or right fork**, until the turn desire starts. Select 250m for the former distance or 300–400m to check conditions earlier. It requires `AutoBlinkerControl=2`, `LaneChangeNeedTorque=0`, active lateral control, a speed of at least 10km/h, a detected right lane and the existing right-side availability check. The additional rear gate uses fresh OEM BSD warnings only; corner distances and the former 20 m threshold are not used. Every front target in the right destination lane must be at least 5 m away now and satisfy `distance + relative speed × 3 seconds >= 5 m`. The full right-target list includes close objects omitted from the representative lead. Stale or faulty radar/BSD input blocks initiation. No detection or a constant-speed projection guarantees a safe gap; existing side-object admission remains in force.

After one second of qualifying conditions, the existing physical-indicator path requests the right lamp. Native Kick passes the physical lamp of an admitted ATC request started at or above 30km/h to ordinary lane-change admission. Manual/model display-only signals and remaining flashes after cancellation stay excluded from automatic steering. The existing four-second start wait and 15-second total request limit remain. Driver intervention, BSD, front-gap, lane or input failures still cancel waiting immediately, so no minimum flash count is guaranteed. Signals started below 30km/h remain indication-only until they end. Feedback from starts at or above 30km/h enters the unchanged ordinary lane-change logic; no separate lane-change command is sent. A repeat requires observed completion, lamps off, two seconds of waiting and a fresh condition check. Steering before a request restarts the one-second confirmation. After a request, steering/manual intervention, lost inputs or a failed start cancels repetition in the current TBT window. Manual/remote admission is unchanged. Existing ATC turns/lane changes remain available. The add-on is inactive in mode 0 (off) and 3 (speed only). On restart, the retired mode 4 migrates to mode 1 with the add-on enabled, without newly enabling speed control. Desktop tests are not physical lamp or road acceptance.

The right-turn distance option only supplies a physical right-indicator request. Existing ATC preparation, audio and DesireHelper lane-change decisions retain the implementation from before this add-on. The add-on may request its lamp during matching ATC right-lane or right-fork preparation when its conditions pass; it does not rewrite navigation commands, lane-change desires or existing ATC entry gates.

The lane-change announcement plays once when an ATC lane change actually starts, including each subsequent lane, instead of at the navigation preparation transition. Navigation countdown waits for the sentence to finish once; vehicle alerts, including urgent warnings, can still interrupt immediately. This announcement does not play for a lane change initiated by the driver's ordinary turn signal, even when navigation points in the same direction.

| Participant | Responsibility | Not responsible for |
|---|---|---|
| Driver | Check mirrors, blind spot, and closing traffic; select a safe gap; signal; cancel or intervene when needed | Delegating the safety decision to the system |
| carrotpilot entry gates | Wait before entry and evaluate configured torque, lane-line, BSD, and side-object conditions | Guaranteeing a safe gap or designing the lane-change angle |
| comma driving model | Generate a scene-appropriate driving path after receiving the lane-change request | Guaranteeing blind-spot and rear-traffic safety for the driver |
| Vehicle controller | Track the model path within vehicle and safety limits | Redesigning the path requested by the model |

## What happens in order

1. The driver checks mirrors and the blind spot and judges both distance and closing speed.
2. After selecting a safe gap, the driver activates the turn signal. An ATC-requested lane change follows the same remaining process and still requires driver supervision.
3. carrotpilot enters `preLaneChange` and evaluates the configured delay and entry gates.
4. When the gates pass, it sends a left or right lane-change request to the model.
5. The comma driving model generates the lane-change path and the vehicle controller tracks it.
6. The driver continues supervising and immediately steers to cancel or take control if conditions become unsafe.

A lane change you asked for with the turn signal ends once you have pushed the wheel against it for 0.3 s (added up within half a second; with the lever latched, or within 1 m of the line, see "refusal" below). The screen, the signal and the model's memory then end together. A shorter touch is not taken as a cancel. Any touch still ends it at once after the car centre has crossed the line with the signal on, and while it waits to start at 55 km/h or below. With the signal already out, 0.3 s against it ends it too. If the signal is still on afterwards, pushing toward that side for 0.3 s without a break asks again (above 55 km/h, when a lane is seen on that side and it passes the lane-line, BSD and side-vehicle checks, and not while the car slows by more than 1 m/s², as before a corner). A change the hand has touched, or that was asked for again this way, goes only to the lane you first asked for: even with the lever latched, the lane after it takes a new press. A change that ATC started ends on any touch against it.

The same maneuver can feel faster or slower with different scenes or installed model versions. That can be a difference in the model-generated path; `LaneChangeDelay` does not change the speed of a maneuver already in progress.

The driving model follows a lane-change request for 5 s, so the car can go on to that side after the request has ended. When you refuse the change before the line, the change therefore ends and the request is taken out of the model's memory as well (the memory on the Ioniq 5 PE with the built-in CD210 model). These count as a refusal:

- Pushing the wheel against it for 0.3 s (added up within half a second), or for 0.75 s without a break while the lever stays latched to that side. Once the car has come within 1 m of the line it takes that push and the car going back 0.6 m, as a push near the line mostly settles the car in the new lane.
- Pressing the lever to the other side (what exactly counts is under the lever settings below). This also holds when the change is already over on the screen, as long as the car is before the line and no more than 5 s have passed since its start. That only ends the change; it does not ask for the other side. Latched there, it asks for that side.

## What the lane-change settings control

### `LaneChangeNeedTorque` — entry confirmation

| Value | Behavior |
|---:|---|
| `-1` | Disable automatic lane changes requested by the driver's turn signal |
| `0` | Start when the other gates pass, without a separate driver steering-torque confirmation |
| `1` | Require the driver to apply steering torque toward the target lane before starting |

Value `1` can reduce unintended immediate entry for drivers who signal well in advance. Torque confirmation is not a safety-confirmation button; the driver must check again before nudging the wheel.

### `LaneChangeDelay` — wait before entry

The displayed value is multiplied by `0.1 seconds`. For example, `10` means 1.0 second.

This setting changes only the wait **before the lane change starts**. It does not change the crossing speed, steering angle, or completion time. Expiration of the timer also does not mean the gap is safe.

### `LaneChangeBsd` — vehicle BSD handling

| Value | Behavior |
|---:|---|
| `-1` | Ignore the BSD signal in the entry gates |
| `0` | Block automatic entry while BSD is active, but allow the driver to override by applying steering torque in the same direction |
| `1` | Do not start while BSD is active, even with driver steering torque |

Vehicle BSD is an assistive signal. It cannot cover every fast-closing vehicle, motorcycle, object outside its sensing area, adverse condition, or sensor fault. Never interpret the absence of a BSD warning as proof that no vehicle is behind you.

### ATC lane change entry

The conditions when automatic turn control (ATC) moves into the neighbouring lane before a turn or a fork. There is no setting for them.

- To the **left** (`fork left`, `atc left`) it starts only on the driver's steering torque toward that side.
- To the **right** without torque, the right line must read as a white or blue dashed line (vehicle values `10`, `15`, `30`, `35`) for more than 0.2 s, with the line information under 0.35 s old, no right vehicle BSD or rear-corner warning (and the BSD input alive), no car alongside or BSD hold, and every car ahead in the target lane more than 5 m away now and 3 s from now. When a new lane opens to the right of the rightmost lane, ATC also starts across a line that `LaneLineCheck` (below) allows, under the same conditions; a dashed line still needs the 0.2 s check.
- ATC without torque does not start while that side's OEM BSD is on or, at a highway fork, inside a same-side exit that leaves before the route's exit (when the stock navigation reports its exits).
- A change into the next lane starts on the same dashed check, or on a newly opened lane, only when the previous change crossed its line before it finished; otherwise it needs steering torque.
- An ATC request starts once. The driver steering against it or the fork cancel cue ends it at once, and it does not start again while the same guidance lasts. A change that has started goes on until the model ends it.
- Below 30 km/h no lane change starts or waits. The turn desire comes as soon as the maneuver is classified as a turn (the road edge on that side more than 4 m away, or within 20 m of an ATC turn below 35 km/h with no lane beside the car). Past 80° of steering with the model's turn easing, the turn desire is off for 10 s.
- A turn request (ATC or the right latched lever) enters the driving model as one asked a little while ago, because a new one makes the model draw a turn on a straight road too. The model remembers it for 5 s. If the wheel is more than 10° into the turn by then, it goes on remembering until the car has turned 20°. If it had forgotten, turning the wheel more than 60° that way brings the request back as long as it is still on. After the 5 s this holds at 25 km/h or below and for 25 m. Pushing the other way for 0.25 s while the wheel is into the turn, or letting the lever go, refuses the turn and clears it at once. After that only the lever latched again or the next turn announcement brings one back. A push with the wheel on the other side, to swing out for the turn, refuses nothing (Ioniq 5 PE, built-in CD210 model).

### `AtcLaneCount` — ATC lane count

When TMAP's lane guidance for that turn point (within 80 m) arrives, it is used before the node-link. TMAP tells the car's lane and the route lanes, so the lane changes start at **the changes to the nearest route lane × `AtcLaneChangeTime` s (default 8) of travel at the road limit + the turn-desire distance** (never shorter than the original, at most 1000 m). Forks (highway exits) are placed the same way, finishing 2 s before the fork. Already in a route lane, ATC does not change lanes. The number of changes is logged at the end of `carrotMan.atcLanes` as `,t<changes>`.

The original ATC starts its lane changes for a turn 160-350 m ahead by road limit, whatever the road's width: at the edge of a five-lane road it must change lanes four times in that distance before a left turn. This setting starts earlier from the direction's lane count in the Korean standard node-link.

| Value | Behavior |
|---:|---|
| `0` (default) | The original distance |
| `1` | On a road of three or more lanes, each lane beyond two adds `AtcLaneChangeTime` s of travel at the road limit (up to 1000 m): four lanes at 50 km/h with 5 s, 200 m → 339 m |

The node-link file (about 32 MB for the country) is not in the repository: after an update carrot-man downloads it once from the GitHub release `nodelink-20261128` when `/data/navigation/nodelink/nodelink_kr.nlk` is missing or its hash differs. Until then, or if the download fails, `1` behaves as the original; a failed download is retried after an hour. The file is built with `tools/navigation/nodelink_nlk.py` from `MOCT_LINK.shp` of the ITS National Transport Information Center. Once a second the lane counts are looked up on the link matching the heading where the car is and 30 m before the turn, and logged in `carrotMan.atcLanes` as `here,before the turn`.

### `AtcLaneChangeTime` — ATC time per lane change

Seconds of travel (at the road limit) allowed per lane to cross before a turn or a fork (a highway exit included; a fork's changes are placed to finish 2 s before it). Default `8` (previously `5`), leaving room to wait for a gap in traffic; `3`-`15`. An exit from lane 1 to the lane-3 side at 100 km/h starts about 500 m before instead of carrot's 350 m, at most 1000 m. Unused when `AtcLaneCount` is `0`.

### `AtcTurnPointShift` — ATC turn point shift

TMAP's turn point is one point of the junction, not where the car turns. Over 30 logged turns a left turn's heading change began about 11 m before TMAP's point and a right turn's about 6 m after it, so a right turn's phase (blinker, turn desire) and turn slowdown came early and a left turn's late. With `1`, ATC takes a left turn's point 10 m earlier and a right turn's 7 m later for the start of the turn phase, the slowdown to the turn speed and the turn end. TMAP's lane guidance and the distance on screen keep TMAP's distance. The default `0` uses TMAP's point, as the original did.
### `AtcGapSeek` — ATC ease off when blocked

When the lane toward a turn is queued, a car keeps sitting in that side's blind spot and the ATC lane change never starts. On a Seoul round-trip log (TURN-070-23) the right blind spot was lit for 30 s from 337 m before a right turn (24-36 km/h); the car never changed lanes and missed the turn. A driver eases off, lets that car go and slots in behind it.

With `1`, once an ATC lane change toward a turn has waited over 2 s for a car in that side's blind spot, the speed is capped 12 km/h below where the wait began (at least 20 km/h; source `gap` on screen). It acts 60-1000 m before the turn point and from 20 km/h, and ends when the blind spot has been clear for 1.5 s, the lane change starts or the ATC request changes. It lasts at most 25 s per request and does not come back for that request once the driver presses gas or brake. The lane change itself still starts only on its own BSD and lane checks. In a packed queue the next car may close up at once and it may not help. The default `0` is off.

### `ShareData` — ONNX lane and BSD detection

Enable **Carrot Web → Settings → Driving → Steering → ONNX Lane & BSD → ONNX Lane and BSD Detection**. This setting runs the lane-type ONNX. Camera BSD has a separate `OnnxBsdEnabled` switch in the detail screen and defaults to off; an existing saved `ShareData` value is preserved. The service starts after onroad initialization and model/CAN/Panda readiness have settled for 0.5 seconds. Engaging cruise is not required. It stops offroad and waits again at the next onroad start.

- **`ShareData` on:** the comma device continues lane-type classification. Inference does not run on the phone.
- **`OnnxBsdEnabled` on:** the wide-camera BSD ONNX runs in addition to lane classification. It alternates across configured sides whose model-estimated lane width is at least 2 m; speed and lane-change direction do not gate detection.
- **`OnnxBsdEnabled` off:** the BSD ONNX network is unloaded, so BSD inference and use of its result stop while lane classification continues. The visual service and camera subscription remain for lane detection and snapshots. Vehicle-provided BSD is unaffected.
- **Off:** the vision service stops. Its last results expire after their validity period; vehicle-provided lane information and BSD remain available. The setting and mici status display update within a few seconds.

The detail screen exposes these persistent device settings:

| Setting | Range · default | Effect |
|---|---:|---|
| Vision BSD `OnnxBsdEnabled` | On/off · off | Independently enables wide-camera ONNX BSD inference |
| Lane confidence `OnnxLaneThreshold` | 0–100% · 25% | Accept lane classifications at or above this confidence |
| Lane interval `OnnxLaneIntervalMs` | 50–2000ms · 400ms | Shorter intervals update more often but may increase device load |
| BSD confidence `OnnxBsdThreshold` | 0–100% · 94% | Activate camera BSD when the near-vehicle class reaches this confidence |
| BSD hold time `OnnxBsdSmoothingMs` | 100–500ms · 200ms | Smooth confidence; once active, BSD clears 15 percentage points below the activation threshold |
| BSD interval `OnnxBsdIntervalMs` | 50–1000ms · 250ms | Shorter intervals check more often but may increase device load |

If an ONNX inference takes longer than its configured interval, the service waits one interval after it finishes before starting another. Under sustained load, detections update more slowly; existing lane/BSD freshness limits still apply.

The ONNX detail screen keeps the feature toggle at the top and shows the wide-camera BSD detection-area editor in a separate card directly below it. Runtime state, lane/BSD tuning, and diagnostics open from the simple **Expand/Collapse advanced settings** text at the editor's lower right and are collapsed by default. The routine camera-waiting state is not shown beside that text. Select left or right above the image, then choose a point from the basic rectangular picker at the image's upper left, where entries use `1(L)` and `1(R)`, or tap its numbered label directly. Tap the selected point again or briefly tap an empty position to clear the selection; dragging anywhere in the editor while a point is selected moves only that point. Zoom, viewport panning, and whole-area dragging are omitted so they cannot compete with point movement. When no point is selected, a short tap on an empty position adds a new point without a separate mode. The selection state takes priority in the lower-left image status. Each newly received camera JPEG replaces the single last-frame copy in browser cache and current-session memory. If a new frame is unavailable, the editor shows that last frame, then a more strongly dimmed default road example when no cached frame exists. The example keeps the earlier compact editor height and fills the entire editor with the road graphic without an empty upper band. The point picker and real-image reminder overlay the detection graphic, while points, labels, and area lines remain on a separate crisp layer above the dim background. The example cannot be used to save an area. Saving is allowed only after receiving a real image in the current session; otherwise the editor asks the user to refresh the real image and set the area again. The invisible touch target remains generous. Use **Refresh image**, **Undo point**, **Reset points**, and **Save area** for the primary workflow. The two equal-width **View road camera** and **View wide camera** buttons directly below those actions open their images in pop-up dialogs. Mounting position and vehicle geometry affect the detection area; adjust it while parked and treat the result only as driver assistance.

The mici VISION card shows left/right lane types and the latest processing time. When `OnnxBsdEnabled` is off, the BSD ONNX network is unloaded and camera BSD is in standby; lane detection and vehicle-provided BSD remain available. The visual service and wide-camera subscription remain active for lane detection and snapshots. When enabled, BSD distinguishes standby, no detection on the evaluated side, and detection. The card and warning indicators remain visible with the camera hidden. A BSD wall is amber for vehicle/OEM-only detection, blue for vision-only detection, and light red when both sources detect that side. Left and right are colored independently.

OpenCV is included with the update and installed automatically during normal device startup. No separate pip command or internet connection while driving is required. Standby means BSD is not being evaluated; no detection does not guarantee that the entire blind spot is clear.

The BSD classifier preserves the annotated area's aspect ratio by padding it to a square input. Its three outputs distinguish no nearby vehicle, a blind-spot threat, and a distant/rear vehicle; only the blind-spot-threat class activates camera BSD.

### `LaneLineCheck` — lane-marking handling

| Value | Behavior |
|---:|---|
| `0` | Use lane-color information supplied by the vehicle and block yellow markings (motorway and ramp exception below) |
| `1` | Judge using broken/solid marking types |
| `2` | Judge using marking types, but allow driver steering torque to override a solid-line block |

At night on a motorway the stock camera can read a white line as yellow for seconds. With `0`, a yellow marking therefore does not block the driver's lane change where the stock navigation's road class is a motorway or its IC/JC ramp, the model sees a lane beyond the line, and there is no car or BSD warning (until 2 s after it goes off) on that side. The real yellow line beside the median does not read as dashed, so a yellow marking that is not dashed (solid or double) is crossed only once the lane beyond it has been in view for more than 60 m (an emergency bay is about 40 m). ATC still crosses a yellow marking there only with the driver's steering torque toward it. On every other road yellow markings block as before. The model can take a wide shoulder for a lane, so check that it is a lane before you signal.

ATC has no extra one-second wait after detecting a solid line. When a new lane opens on the right, `0` blocks yellow markings but can allow an automatic lane change at a white solid line or a marking of unknown color if other conditions are met. Both `1` and `2` block automatic starts at solid lines. When the marking becomes dashed, ATC still checks the marking and surrounding traffic for about 0.2 seconds.

Right ATC applies the same setting to a new lane that opens after a lane change. It must confirm the previous crossing and completion, detect the rightmost lane again, and recheck traffic and blind spots as the new lane opens. An opening that remains visible from the previous maneuver does not count as a new one.

The camera or vehicle can misclassify markings, and value `2` does not make crossing a solid line safe or legal. The driver must verify road markings and applicable traffic rules.

### Turn-signal lever (Hyundai CAN-FD)

Hyundai CAN-FD cars also read the lever itself (`0x3C1`), separate from the lamp: every press is counted and the lever position (released, one-touch, latched) is known, so a press made while the lamp is already flashing is seen.

Panda/SPAS also supports the ECAN 0x417 (8-byte) lever input identified in Carnival logs. It selects one observed lever protocol at startup, preferring 0x3C1 when both are present. The selected input must have a valid checksum, fresh reception and an established neutral state; lamp status 0x413 is not a substitute for driver input. Restart after updating and verify physical indication on the vehicle.

- A press after the car centre has crossed the line during a lane change (from the model lane lines) asks for the next change; a press before the crossing is ignored, so it never crosses two lanes at once. Without a detected crossing only a press in the finishing phase counts. The queued request keeps the turn signal on until the next change starts, which needs no steering torque but still passes the existing lane-line and BSD checks; if it stays blocked it is dropped after 5 flashes (about 4 s).
- `BlinkerLatchedTurn` (km/h, `0` = off): at or below the set speed a one-touch press, then latching the lever after the lamp has lit, gone dark and lit again (about 0.8 s), is a left/right turn; a plain latch or a one-touch press is a lane change (a latch can hold the signal for the next lane); no lane change starts while the lever is still in the one-touch position (a latch passes through it for about 0.1 s). Above the set speed a latched lever is a lane change only. While the turn model is active, however it was started (lever or automatic turn), the cluster background flashes red, the same display as a held paddle.
- `LeverTurnIntent` (latched lever turn intent, default on, trial): with the lever latched at or below the `BlinkerLatchedTurn` speed, the model's lane lines, road edge and path shape decide, once per latch, whether you are turning. It decides only after 0.5 s of latch, at 8-35 km/h, with lateral control on and no lane change under way, under 25° of steering and if the wheel has not already passed 40° in this latch; never while inactive or stopped. When it decides a turn and on the very next frame (about 0.05 s later) the lever is still latched the same way and every existing condition passes (lateral control, vehicle state, turn allowed), that latch becomes a left/right turn exactly like the one-touch gesture above and stays one until the lever is released. Otherwise that latch is not asked again and stays a lane change as before. Tuned on two drives (7 of 11 turns asked, 0 wrong requests in 23 latched-lever lane changes), it can be wrong on new roads. Turn it off to keep a latched lever a lane change as before; the decision and whether it was applied are logged (`turnIntent`) either way. It needs the verified lever direction, so it works only with `CanfdBlinkerKick`. On IONIQ 5 PE with the built-in driving model (CD210) the left lever is judged differently: the request goes out once the chance of a left turn here, learned from 100 hours of this car, stays above 70% for 0.3 s. Below 25 km/h it goes out only once the model path bends at least 8° or the wheel is turned at least 6° to the left. It is judged at 3 to 50 km/h, also while a left lane change waits or in its first second, never out of one that has run longer, and no longer once the wheel has passed 40° to the left in this latch. While the left blind-spot warning is on, and for 2 s after it, nothing is asked (a passed car that falls back behind you releases it sooner, as for a lane change). With a line in sight on the left, or during a lane change, a close car the radar sees in that lane holds the request back too. The request enters the model as a turn already under way and lasts until the car has turned 20° or gone 60 m; releasing the lever or 0.25 s of torque the other way ends it at once. A stop at a light drops it and moving off brings it back. If the left blind-spot warning is on then, the request is taken back instead (the cluster no longer shows a turn either) and goes out again once the car is gone and the chance is still high.
- `LaneChangeLeverWait` (default off): when a one-touch lane change is not approved at once (BSD, side vehicle, lane lines: the existing checks), the turn signal is held and the request waits for 5 flashes (about 4 s) from the press. If it clears in time the change starts; otherwise the request is dropped and the remaining flashes do not start it. A latched lever keeps waiting as before.
- The lever to the other side ends a lane change that still waits or has not reached its line, and the request leaves the driving model's memory too (the memory on the Ioniq 5 PE with the built-in CD210 model). A one-touch press only ends it. Press again, or latch the lever, to ask for the other side. A press within 0.5 s of letting go a latched lever may be the lever springing over: it does not end a running change and does not ask for the other side. A one-touch press against a signal that the car lit for a lane change by hand only ends that signal (`CanfdBlinkerKick` cars).
- With the cruise cancelled and only steering assist on, a lane change you started with the lever still keeps its turn signal until the car is over the line, also when you press the same side again, let a latched lever go early or ask for the next lane right after. CANCEL, the opposite lever and the hazard lights end that at once. CANCEL also ends a lane change that still waits; it does not come back until you use the lever again (`CanfdBlinkerKick` cars).
- A lamp the comma lit and recorded as its own (SPAS lighting on a car with no stock SPAS included) is not the driver's blinker until that record is released, and a lever press on that side is no lane-change request either; to change lanes meanwhile, steer yourself.

### Bluetooth remote lane change

A remote button mapped to `laneLeft/laneRight` (lane change left/right) asks for a lane change that way (`blinkerLeft/Right` only lights the indicator and changes no lane). It is taken only with active lateral control at 30 km/h or above; slower, or without lateral control, the press is dropped silently. The request lasts about 0.2 s: the change starts if it passes the existing lane-change checks (lane lines, BSD, side vehicles, `LaneChangeNeedTorque`) within that time, otherwise the request ends without starting. A remote request raises no ATC automatic indicator request (`autoTurnSignal`). On a `CanfdBlinkerKick` car in a Kick model mode (`CanfdBlinkerKickModelMode` other than 1) that side's lamp lights when the change starts.

## What these settings do not change

- `LaneChangeDelay` delays **entry**; it does not make an active lane change slower.
- There is no normal setting for a lane-change-specific angle, lateral speed, or path shape.
- `CustomSteerDeltaUpLC` and `CustomSteerDeltaDownLC` are advanced vehicle-control values that alter steering-torque rate limits during lane changes on some torque-controlled vehicles. They do not specify the model's target path or maneuver speed, and incorrect tuning can reduce tracking performance and safety margin.
- General steering settings such as `SteerActuatorDelay` and `LatSmoothSec` can affect overall path-tracking timing and response, but they are not lane-change shape controls.
- `DynamicTFollowLC` only eases the braking for the lead that a lane change is leaving: the car holds the speed the change began with while there is room to give the change up. Base TF and the gap to every other lead remain intact. It does not change the lateral angle or crossing speed. `100` disables additional relief.

Braking uses only the currently selected leads; side radar candidates and stored entry vehicles never become additional braking obstacles.

## Safer operation

1. Check the rear-view mirror, side mirror, and blind spot before signaling.
2. Check whether a vehicle is closing quickly, not only its current distance.
3. With immediate entry (`LaneChangeNeedTorque=0` and a short delay), treat activation of the turn signal as permission for the maneuver to start.
4. If you normally signal well in advance, use torque confirmation (`LaneChangeNeedTorque=1`) or an appropriate entry delay. Check again immediately before entry.
5. Keep hold of the steering wheel throughout the maneuver and intervene if rear traffic accelerates or the adjacent-lane situation changes.
6. If BSD or side-radar blocking repeatedly behaves unexpectedly, do not continue relying on it; verify vehicle support and inspect logs.

## If a lane change felt too abrupt and endangered rear traffic

Separate two questions:

- **Was the crossing motion itself abnormal?** Use logs to investigate the model, path tracking, device mounting, and road conditions.
- **Was the gap safe when entry began?** Even a normal model path can create a collision risk when started in front of fast-closing rear traffic.

With immediate-entry settings, the sequence “signal first, then check behind” is especially dangerous. The system can chiefly control when entry is permitted; the driver must select the moment that is actually safe.

Related: [Understanding Settings](settings.md) · [Cruise and Following Gap](cruise-gap.md)

With this option enabled on supported vehicles, a separate observer logs `manualBoundaryObservation` at most once per second to compare manual boundary-approach detection. It briefly remembers driver steering and records approach, hypothetical indication, retreat and tracking failures; it never requests lamps or steering. Observer predictions do not replace the actual indication gates. Clearance uses a provisional 0.9 m half-width, not measured tire contact or confirmed lane-change intent.

### ATC turn indication and straight-through cancellation

ATC indication starts at audioTurn and persists through stops. A fresh cue can start at a full stop in Drive when lateral permission remains valid and steering is fault-free. After the receiver confirms send completion, both lamps staying off for 1.5 seconds permits one recovery attempt per turn, including an initially unlit request. Driver cancellation, communication failure or an unconfirmed send forbids retry. A fresh opposite-turn cue waits at most three seconds for physical completion of the preceding turn.

When a usable TBT point and raw vehicle GPS are available, passage evidence supplements physical turn completion. Continuing straight sufficiently beyond a closely passed point cancels the indication without replaying the same audioTurn. Accuracy, continuity and direction checks disable this location-based cancellation for poor GPS, missing points or curved approaches. Fresh navigation status reporting guidance ended or off-route also releases automatic indication. Physical lamps and road behavior still need validation.


A TBT hold with confirmed transmission and illumination continues through a receiver `driver_override` status until normal completion or the driver steering cancellation. A missing initial transmission acknowledgement or invalid communication/vehicle input prevents hold output.

## Stock navigation routes and ATC

`VehicleNaviRouteDrive` (vNAVI Route Driving) is OFF by default. It uses compatible stock TBT turn/fork guidance for ATC and builds a local route from map roads and the current instruction. It does not recover the entire stock route; ambiguous nearby parallel roads or branches suppress route synthesis. Connected external navigation and external destination guidance take priority.
