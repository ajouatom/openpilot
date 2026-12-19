# Speed and Deceleration Settings

[한국어](../ko/speed-deceleration.md)

> **Experimental Naver branch in this fork:** Tmap and Naver feed the common
> controller. A new guidance session can change the navigation owner. Transport
> loss alone retains the last valid snapshot until its lease expires: 2 seconds
> for Naver, 4 for legacy Tmap and 10 for Carrot Navi v2. Explicit Naver stop or
> arrival ends the session immediately; the same session ID cannot reactivate.
> The navigation owner and actual deceleration provider can differ. Bump, camera,
> route and device validation remain in progress; this is not driving acceptance.

A verified current Naver bump with positive remaining distance uses the same
target, approach, endpoint and accelerator behavior as Tmap. Missing road
category is not treated as highway, but explicit highway categories (0/1) still
block bump control. Stale or ambiguously paired distances are not reused, so
deceleration may be unavailable. Full mapping and real-drive acceptance remain
separate work.

> [!NOTE]
> This is the canonical English user guide maintained with the `carrot-wip` code. When user-visible behavior changes, update this document together with the related code and tests.

This page explains the **speed and deceleration settings** in the current code: event targets, deceleration distance, stock-navigation CAN, road-limit adjustment, speed bumps, curve/route/model speed, and traffic-light stop adjustment.

Change them in **Carrot Web → Settings → Driving control → Speed and deceleration**.

### Speed and distance units

Turn off **Use Metric System (IsMetric)** in Device settings to show speed settings, presets, defaults, popular values and change history in mph. Distance settings use ft, or mi for settings with a longer distance range. Numeric entry and +/− adjustments use the displayed unit. Examples explicitly labeled km/h, cm or m in descriptions retain those reference units.

Existing saved values and profiles are not migrated. Settings already interpreted in the selected speed unit, including cruise presets and button increments, keep their numeric values with the correct label. Settings stored in fixed km/h, cm or m are converted in the editor; entries are rounded to the existing integer storage precision and the resulting value is shown. Confirming an unchanged entry does not rewrite it.

Holding cruise +/− moves to the next/previous 10 km/h boundary in metric mode or 10 mph boundary in imperial mode. Existing acceleration, minimum/maximum speed and section-control relock conditions still apply.

> [!CAUTION]
> These settings can affect desired speed and the deceleration plan. Route, speed-limit, distance, and model inputs can be missing, late, or incorrect. The driver must always monitor the road and intervene immediately.

## Five sections

1. [Speed cameras](#speed-camera)
2. [Road speed limit](#road-speed-limit)
3. [Speed bumps](#speed-bump)
4. [Curves and turns](#curve-turn)
5. [Traffic-light detection](#traffic-light)

## The lowest candidate becomes the final desired speed

The code collects several candidates and selects their minimum as `desired_speed`:

| Candidate | Representative setting/input |
|---|---|
| Camera, average-speed zone, speed bump | Safety-event input, `AutoNaviSpeed*` |
| Road limit plus offset | `AutoRoadSpeedLimitOffset` |
| Vision curve | `AutoCurveSpeedFactor`, `TurnSpeedControlMode` |
| Route turn | `MapTurnSpeedFactor`, `TurnSpeedControlMode` |
| Separate automatic turn control | `AutoTurnControl*` |

If raising one value produces no change, another source may already be lower. Check the displayed source, event type, target limit, and remaining distance together.

> [!NOTE]
> CarrotMan and CarrotLink are not currently supported. Features requiring external route, turn-by-turn, or road input may be unavailable in a given setup; describing their internal calculations does not imply support for those former connection methods.

### Catalog defaults and initial Params can differ

| Parameter | Catalog default | Initial Params value |
|---|---:|---:|
| `AutoNaviSpeedCtrlEnd` | 6 | 7 |
| `AutoRoadSpeedAdjust` | 0 | 50 |

Record the value currently shown on the device before changing anything.

<a id="speed-camera"></a>
## 1. Speed cameras

The related settings are `AutoNaviSpeedCtrlMode`, `AutoNaviSpeedCtrlEnd`, `VehicleNaviSpeedCtrlEnd`, `AutoNaviRearCameraHoldDistance`, `AutoNaviSpeedDecelRate`, `AutoNaviSpeedSafetyFactor`, `GpsSpeedCalib`, `AutoNaviCountDownMode`, `VehicleNaviCanControl`, `VehicleNaviSchoolZoneControl`, `VehicleNaviDecelCancel`(`VehicleNaviDecelCancelBox`, `VehicleNaviDecelCancelMobileZone`, `VehicleNaviDecelCancelBump`, `VehicleNaviDecelCancelUnknown`, `VehicleNaviDecelCancelEarlyWarning`), `VehicleNaviSectionAvgControl`, `VehicleSpeedCameraControlMode`, and `VehicleSpeedCameraDistanceTime`.

### `AutoNaviSpeedCtrlMode`

| Value | Events used for deceleration |
|---:|---|
| `0` | Disabled |
| `1` | Fixed cameras and average-speed zones |
| `2` | Mode 1 plus speed bumps |
| `3` | Mode 2 plus mobile-camera events |

The event type, limit, and distance must all be valid. An average-speed zone retains its target until the end distance; mobile-camera events are used only in mode `3`.

### Stock-navigation CAN control

Active external safety alerts take priority. Once an external camera and any rear-camera hold have cleared, an eligible stock camera uses the stock completion time even while the app continues route guidance. A new external camera uses the external time again.

`VehicleNaviCanControl` selects when exact camera and speed-bump distances from stock navigation are used on supported Hyundai/Kia CAN-FD vehicles. Always apply in mode `1` means independent of stock route guidance.

The Kia EV4 uses stock-navigation camera and speed-bump distances and route information. Section average-speed integration is undergoing validation. Route-dependent modes require valid current-route information, and empty EV4 route messages do not extend its freshness period.

A current camera warning is associated only with a nearby distance candidate with the same limit. If only a distant same-speed camera is available, the current warning uses its own virtual distance while the distant camera remains queued for a later approach.

| Value | vNAVI future-event scope |
|---:|---|
| `0` | Disabled |
| `1` | Always use cameras and bumps |
| `2` | Always use cameras; use bumps only when they match the calculated route |
| `3` | Use both cameras and bumps only when they match the calculated route |

A route match requires vNAVI to mark the current segment as `calculated_route=1` and the future event's path index to equal the current path. With no route, during recalculation, on a path-index mismatch, or when route data is more than two seconds old, mode `2` rejects queued bumps and mode `3` rejects queued cameras and bumps. This filter applies only to future distance profiles. Current camera states confirmed directly by the vehicle remain controlled separately by `VehicleSpeedCameraControlMode`.

The Kia PV5 also holds a section speed cap after a section alert. A currently active section confirmed directly by the PV5 remains effective in `VehicleNaviCanControl` modes `1`–`3`. It retains the cap after the brief alert ends and releases it when navigation enforcement ends, on early exit, on conflicting limits, or after more than one second of signal loss.

PV5 section control does not calculate average speed or remaining distance. Restarting, losing signals, or re-enabling the setting requires a new section alert, so the cap may not resume immediately within a zone. Recorded driving validates entry, retention within the zone, and early exit; passage through the actual enforcement endpoint remains to be validated. `VehicleNaviSchoolZoneControl` remains unsupported on the PV5.

This experimental control is off by default. First verify that the displayed event type, limit, and remaining distance match the road, and disable it immediately if they do not.

### Stock-navigation camera kinds

The current stock warning (0x4A3) carries no camera kind. The kind of the preview received about 2 km ahead (0x4BE) is attached to the warning with the same limit at the same position. A warning starts about 6.1 m per km/h of the limit before its camera (about 366 m at 60 km/h), so only previews at that position match. A warning of unknown kind still decelerates as before.

| Preview kind | Navigation icon | Handling |
|---|---|---|
| Fixed speed camera | Red square | Always decelerates; no skip |
| Signal-and-speed | Traffic-light icon | Always decelerates; no skip |
| Rear speed, rear signal-and-speed | — | Always decelerates; no skip (identified by the preview's rear flag) |
| Mobile enforcement zone | Blue circle | Decelerates when `AutoNaviSpeedCtrlMode` is `3`; ignored at `2` or lower |
| Mobile-camera box | — | Decelerates; can be cancelled with the deceleration cancel request |

A warning that also carries a fixed, signal, or rear camera always decelerates, even inside a mobile zone.

### `VehicleNaviDecelCancel` (deceleration cancel request)

When enabled, while engaged and one of the kinds enabled in its details is decelerating, one press of cruise `+` or a gas tap (accelerator pressed for under 0.4 s) cancels that deceleration. The input does not raise the set speed (neither `+1` nor the gas-tap `+10`), and the cancel applies to that one camera or bump; the next one decelerates again. While disengaged, below about 18 km/h, or when that kind is not actually decelerating, `+` and the gas tap keep their normal resume/engage/set-speed roles. Fixed, signal and rear cameras, warnings without a preview and section enforcement cannot be cancelled. Off by default.

Per-kind toggles (in the setting's detail screen, on by default so turning on the master enables all):

| Key | Applies to |
|---|---|
| `VehicleNaviDecelCancelBox` | Mobile-camera box |
| `VehicleNaviDecelCancelMobileZone` | Mobile enforcement zone; matters only when `AutoNaviSpeedCtrlMode` is `3`, so zones decelerate |
| `VehicleNaviDecelCancelUnknown` | **[Experimental]** Warnings whose camera kind preview was not received or not understood. It can include signal or speed cameras that send no preview, so **off by default** and must be turned on separately from the master. Not applied at 30 km/h or below (school and senior zones) or inside a section; if a signal, rear or fixed preview is matched after the cancel, that rule applies |
| `VehicleNaviDecelCancelEarlyWarning` | **[Experimental]** For roads/cars where the warning starts earlier than 6.1 m x the limit. Grows the far end of the matching window up to 1.35x so box, fixed and mobile-zone previews are found. **Risk**: a mobile-zone preview attached to the wrong warning can, with low probability, skip a real enforcement camera when the mobile-zone cancel is on or `AutoNaviSpeedCtrlMode` is 2 or lower; always verify. Off by default |
| `VehicleNaviDecelCancelBump` | Stock-navigation speed bump. The input is used only while the bump target (from the speed-bump settings) is below the set speed, i.e. actually decelerating, and cancels the nearest bump only |

### `VehicleNaviSectionAvgControl`

When enabled, the section limit multiplied by `AutoNaviSpeedSafetyFactor` is the target average speed. The controller converts between vehicle and cluster speed using the measured speed ratio. Time gained by driving below the target can automatically be used up to the cruise set speed. The section cap applies again when the time runs out, and leaving the section resets the calculation.

Cruise and accelerator inputs retain their normal behavior. Normal point-camera deceleration also applies at the start, at an intermediate camera and near the end of a confirmed section.

### `VehicleSpeedCameraControlMode`

This setting applies only to camera, average-speed-zone, and 30 km/h zone deceleration received over vehicle CAN. It does not affect camera information from Carrot Navi.

| Value | Accelerator behavior |
|---:|---|
| `0` | Disable vehicle-received camera deceleration |
| `1` | Always apply deceleration regardless of accelerator input |
| `2` | Once the camera target is below vehicle speed and actual deceleration has begun, a new accelerator press overrides the current event and keeps the highest speed reached during the override as its lower bound |
| `3` | Suspend vehicle-received camera deceleration while the accelerator is pressed and resume it after release |

In mode `2`, an accelerator held from before actual deceleration begins does not pre-arm a floor. A new press during actual deceleration is treated as a request to ignore the current event, and the floor rises to the highest speed reached while accelerating. Releasing the pedal does not permit further slowing below that floor during the same event. Braking, stopping, a speed-limit or deceleration-source change, or the end of the event clears it.

On the Kia PV5, a matched camera distance remains active through brief notification pulses only while fresh stock-navigation messages continue to report the same enforcement limit. When enforcement ends, the limit changes, or either message is lost for more than one second, the current and queued camera distances are cleared.

A queued distance alone cannot trigger deceleration, including after the current camera's distance is exhausted. A new valid warning without a newly received matching distance uses the virtual distance below; an unchanged warning for a completed camera cannot restart it. PV5 route departure is not detected independently: cancellation relies on stock navigation ending or changing its enforcement state.

### `VehicleSpeedCameraDistanceTime`

When the vehicle supplies only an enforcement speed without an exact camera distance, this setting creates a virtual deceleration distance. At a 50 km/h camera, `6.0 s` produces about 300 m and `6.2 s` about 310 m. A live change is applied within about one second.

On supported CAN-FD vehicles, this also applies when no nearby camera distance matches the current warning. A new warning or a limit change starts a fresh virtual distance, which decreases with travel. Once the distance is exhausted, the cap remains while the warning is active; the virtual distance does not repeatedly restart at its full length.

### `AutoNaviRearCameraHoldDistance`

When external navigation reports a rear speed or rear signal-and-speed camera (TMAP types `75/76`), keep the target-speed cap beyond the camera position. The default is **100 m**, the range is **0–300 m**, and the step is **10 m**. `0` disables the extra hold. Increasing the value holds farther beyond the camera; decreasing it releases sooner.

The camera position is captured within the final 50 m and then tracked by traveled distance. The hold survives guidance removal or a switch to the next camera or bump. A lower speed required by another control still takes precedence. Stopping does not consume the hold distance. The display shows the rear-camera hold and remaining distance; the countdown ends at the original camera position.

External disconnection, off-route status, a new navigation session, a traveled-distance reset, or disabling camera deceleration clears the hold. Stock CAN does not identify rear-camera types, so it uses its active warning to retain the cap without this extra distance. The configured distance does not guarantee that measurement by the actual camera has ended.

### `AutoNaviSpeedSafetyFactor`

    camera target = received limit × safety factor / 100

| Limit | Factor | Target |
|---:|---:|---:|
| 60 km/h | 100% | 60 km/h |
| 60 km/h | 105% | 63 km/h |
| 100 km/h | 95% | 95 km/h |

This does not guarantee speedometer error or any legal tolerance. A wrong input limit produces a wrong target.

### `GpsSpeedCalib`

GPS true speed calibration. Off by default. It learns the difference between the wheel-measured vehicle speed and the GPS speed to find the true speed. Learning continues on every drive whether this setting is on or off; the setting only decides whether the learned value is used.

When on, the C4 driving screen shows the true speed in small digits under the current speed, and until learning is done a `속도 보정 중 N%` (calibrating) badge appears at the top right. Speed-camera and section slowdowns aim at the true speed, so the speed when passing a camera rises (for example about 6%; with `AutoNaviSpeedSafetyFactor` at 105% the true speed is 105% of the limit). Cruise, curve and speed-bump targets do not change, and slowdowns stay as before until learning is done. With `VehicleNaviSectionAvgControl` on, the stock-navigation section target is left to that setting and not changed.

It learns only with good GPS reception (accuracy within 5 m), at 36 km/h or faster, while driving steady (within ±0.3 m/s²), straight (steering within 5°) and flat (grade within 2%). A value appears from 300 samples (about 5 minutes of steady highway driving); it is saved every minute and all drives add up. After a tire or tire-pressure change it moves to the new value after about 6 hours of driving.

Check the learning state and the error in Carrot Web's Calibration Status dialog. This has not been verified on the road yet; after turning it on, check the speed at the next cameras yourself.

### `AutoNaviSpeedCtrlEnd` and `VehicleNaviSpeedCtrlEnd`

External camera alerts use `AutoNaviSpeedCtrlEnd`. Stock navigation (vNAVI) cameras use `VehicleNaviSpeedCtrlEnd`. Both allow 3–20 seconds in one-second steps. Speed bumps, curves and virtual camera distance have separate settings.

At the first startup after updating, a missing stock setting inherits the previous valid completion time once. The two values then change independently. A fresh installation initializes both to 7 seconds. The external catalog default remains 6 seconds.

The completion time sets a distance margin at the target speed.

    completion margin = target speed (m/s) × completion time (s)

At a 60 km/h target (about 16.7 m/s), 6 seconds is about 100 m and 10 seconds is about 167 m before the camera. Raising the value aims to finish slowing earlier but can hold the lower speed longer.

### `AutoNaviSpeedDecelRate`

Stock and external navigation cameras and bumps use the configured rate and completion margin directly. No fixed two-second lead or 80% rate scaling is added.

The catalog default and initial Params value are both `120`, corresponding to `1.20 m/s²`. Updating the software does not change an existing saved setting.

The stored value is multiplied by `0.01 m/s²` to calculate the approach curve for cameras and speed bumps:

| Stored value | Rate used | Perceived direction |
|---:|---:|---|
| 80 | 0.80 m/s² | Start earlier and more gently |
| 120 | 1.20 m/s² | Default |
| 200 | 2.00 m/s² | Can start closer and slow more strongly |

The important direction is: **a lower value starts deceleration earlier**. The speed ceiling follows:

    allowed_speed² = target_speed² + 2 × rate × (remaining_distance - completion_margin)

If slowing begins too late, lower this value one step. If it begins too early, raise it. Do not change `CtrlEnd` at the same time.

### `AutoNaviCountDownMode`

| Value | Countdown display |
|---:|---|
| `0` | Off |
| `1` | Turn points and speed events, excluding bumps |
| `2` | Turn points, speed events, and bumps |

When no external safety alert applies and stock CAN navigation is enabled, the countdown can also use valid stock distances. Changing the connection state resets the previous countdown. It estimates seconds from distance and current speed and does not alter the deceleration calculation.

Recommended tuning order: validate event data, set the target with `SafetyFactor`, set the completion position with `CtrlEnd`, and finally tune the approach curve with `DecelRate`.

<a id="road-speed-limit"></a>
## 2. Road speed limit

### `AutoRoadSpeedLimitOffset`

With an active, valid road limit of at least 30 km/h:

    road target = road limit + offset

| Value | Meaning as a final-speed candidate |
|---:|---|
| `-1` | Do not use the limit-plus-offset candidate |
| `0` | Use the limit as received |
| `5` | Use 5 km/h above the limit |

`-1` is not a global off switch. `CruiseSpeed1=0` and `AutoRoadSpeedAdjust=-1` use a negative offset as the condition for a separate safety-factor calculation.

### `AutoSpeedUptoRoadSpeedLimit`

While following a lead, cruise set speed can rise in 5 km/h steps up to:

    automatic ceiling = road limit × setting / 100

All of these must be true: automatic increase is not paused; a lead is within about 60 m; lead speed plus 5 km/h exceeds set speed; and set speed is below the ceiling. `0` disables this feature. SET/- or braking can pause it; RES/+, accelerator input, or a stopped state can release the pause.

### `AutoRoadSpeedAdjust`

> [!IMPORTANT]
> The current code returns before this setting is evaluated when the ceiling calculated by `AutoSpeedUptoRoadSpeedLimit` is below 1 km/h. Therefore `AutoSpeedUptoRoadSpeedLimit=0` effectively disables `AutoRoadSpeedAdjust` too.

| Value | Behavior when the road limit changes |
|---:|---|
| `-1` | Immediately synchronize to the new road target on either increase or decrease |
| `0` | Keep the existing set speed |
| `1–99` | On a decrease only, move to a weighted value between current set speed and new limit |
| `100` | On a decrease, move directly to the new limit |

At 50%, a current set speed of 100 and new limit of 60 produces 80 km/h. This 1–100 branch uses the raw road limit, not the offset or safety factor.

For `-1`, a non-negative offset selects limit + offset; a negative offset selects limit × camera safety factor. Immediate synchronization is especially sensitive to incorrect road-limit input.

### `AutoRoadSpeedOnEngage`

Starts cruise at the road speed limit when it engages. Off by default.

- The first RES/+ engage of a drive starts at the limit when the set speed would be below it.
- Later RES/+ engages return to the previous set speed, with or without this setting.
- Engaging with SET/- starts at the limit instead of the current speed.
- After engaging, the limit is not followed; `AutoRoadSpeedAdjust` decides what happens when the limit changes.

The limit comes first from the navigation app, an external route or the car. Without one, the road-limit sign shown on the cluster is used, and the last sign is kept for 150 m of travel after it disappears. The cluster sign is read only on Hyundai-group CAN-FD cars whose cluster sends it. With no known limit, engaging starts at the current or previous speed, as when the setting is off.

The cluster sign also caps the `ApplyModelSpeed` model speed-up (limit × 1.1), with or without this setting: a live limit first, else the cluster sign, else the last limit received.

<a id="speed-bump"></a>
## 3. Speed bumps

Speed-bump control uses `AutoNaviSpeedBumpTime`, `AutoNaviSpeedBumpSpeed`, and `AutoNaviSpeedBumpEndDistance`. It requires `AutoNaviSpeedCtrlMode >= 2`, a bump event and distance, and a road category that the code does not treat as highway. A stock-navigation CAN bump must also satisfy the route condition selected by `VehicleNaviCanControl`. With the deceleration cancel request on (`VehicleNaviDecelCancel` + `VehicleNaviDecelCancelBump`), `+` or a gas tap during a bump deceleration cancels the nearest bump.

### `AutoNaviSpeedBumpSpeed`

This is the crossing target in km/h. Raise it to cross faster and lower it to cross more slowly. Vehicle height, suspension, and bump shape matter; an unrecognized bump is unaffected.

### `AutoNaviSpeedBumpTime`

    bump completion margin = bump target (m/s) × setting time (s)

At 36 km/h (10 m/s), 1 second aims to reach target about 10 m before the bump; 3 seconds aims for about 30 m. A larger value finishes earlier. The approach curve still uses `AutoNaviSpeedDecelRate`.

### `AutoNaviSpeedBumpEndDistance`

The speed-bump limit is released when remaining distance is at or below this setting. The stored and displayed unit is cm, so the default `200` releases the limit 2 m before the received bump position. `0` preserves the former behavior through the received point.

This does not move the bump or change its approach curve. Normal longitudinal control restores speed after the bump limit is removed, and the countdown may continue to the received position. Raise the value in 10–50 cm steps when a mapped bump lies behind the physical bump and recovery starts late. Lower it if the vehicle begins accelerating before the actual bump.

As with a camera event, a new accelerator press after a bump signal has begun actual deceleration is treated as a request to ignore that bump. The highest speed reached while accelerating becomes the floor for the rest of the event, and the floor is cleared when the bump event ends. An accelerator held from before deceleration began does not start the override.

If there is no slowing, check mode 2+, event type 22, remaining distance, road category, and the stock-navigation route mode. For late slowing, lower `DecelRate` or raise `BumpTime`; for an incorrect crossing speed, adjust only `BumpSpeed`. If recovery starts late after passing the bump, raise `BumpEndDistance`; if it starts before the bump, lower it.

<a id="curve-turn"></a>
## 4. Curves and turns

There are three distinct sources:

- **Vision curve speed** from predicted yaw rate and speed
- **Route-turn speed** from route/turn input
- **Applied model driving speed** from the model's overall desired velocity

Automatic turn control (ATC) handles a **U-turn** and **arrival** separately. openpilot cannot steer a U-turn, so the driver turns: ATC chimes the turn sound once 150 m before it and slows only to the turn speed (`AutoTurnControlSpeedTurn`); the original slowed to 1 km/h, a crawl in the middle of the lane. Arrival does not slow the car: the destination may be mid-lane or inside a car park, so the navigation announces it and the driver decides where to stop.

**Corner exit:** once the wheel unwinds more than 20 % from a corner's peak of at least 45°, or the model path's curvature falls below 80 % of the corner's peak while 1–3 s ahead it stays at most 60 % of now (the exit of an ordinary curve the wheel never turns 45° through), the curve limits (vision curve speed, route turn speed, ATC turn speed) no longer ask for less than the current speed. They read the curve still ahead, so the car kept braking past the apex, was slowest at the exit and re-accelerated late enough for a following car to close in. They still cap the acceleration as they rise; winding the wheel again (a tightening corner) or straightening below 15° returns to normal. On the model-path side, curvature ahead above 90 % of now (a tightening corner, the other half of an S-bend) or lateral acceleration below 0.5 m/s² returns to normal.

**Accelerator before a turn:** pressing the accelerator under a curve limit keeps that speed as a floor. Within 150 m of a navigation left, right or U-turn the floor, once the pedal is released, follows the curve limit down at no more than 1.3 times it and does not rise again for that limit. While the pedal is pressed it is not limited. Forks and curves away from a turn are unchanged.

**Sparse route lines:** on open roads the navigation polyline has vertices 130-530 m apart, so a gentle curve arrives as one bent vertex. A vertex bending 40° or less is spread over a quarter of its shorter neighbouring segment (6-60 m) instead of read as a kink; a sharper one (a junction turn) stays a corner. The ramp from 중부대로 up to 성남이천로 (a real radius of about 365 m) had been read as a 31 m corner and limited to 24 km/h.

### `AutoCurveSpeedFactor`

The code divides predicted yaw rate by velocity at the same point to obtain curvature. It divides the 1.9 m/s² reference lateral-acceleration budget by the setting ratio, so a higher factor produces a lower curve target. Predicted future velocity is not used directly as a driving-speed target.

The curve target and remaining path distance determine the speed ceiling at the current position. A distant curve permits a higher approach speed; the ceiling decreases toward the curve target as the vehicle approaches. The calculation reserves time for control response and gradual braking buildup. When consecutive fresh model paths confirm that the turn is easing, vTurn recovers promptly to the lowest ceiling from roughly the last 0.25 seconds. A tighter curve limit applies immediately; repeated frames or missing model input do not justify fast release. Actual acceleration still follows the existing acceleration and jerk limits.

Slow or invalid model predictions and isolated yaw-rate spikes are excluded. Late or inaccurate curve predictions can still lead to late deceleration.

The relationship is approximately inverse-square-root: changing 100% to 120% produces about `1 / √1.2`, or 91% of the previous calculated speed. Raise it one step if curves are too fast; lower it if they are too slow.

### `AutoCurveSpeedLowerLimit`

This floor applies to vision-curve and route-turn candidates. For vision curves, it applies to the curve target before remaining distance determines the current approach ceiling. Raising it prevents those sources from selecting a lower speed, which can leave insufficient slowing for a sharp curve. It is not an automatically safe minimum.

### `AutoCurveSpeedTurnLowerLimit`

An intersection-turn floor (km/h, default `0` = off). Only while ATC is in a left/right turn (`turn left`/`turn right`, from about 43-60 m before the turn point) and for 8 s afterwards, the vision-curve and route-turn candidates use this floor instead of `AutoCurveSpeedLowerLimit`. The 8 s keep it through the turn after the navigation has already moved on to the next instruction.

- Ordinary curves, ramps and the ATC approach speed (`AutoTurnControlSpeedTurn`) are unchanged.
- A value above `AutoCurveSpeedLowerLimit` has no effect.
- Example: with `AutoCurveSpeedLowerLimit` 22, a 10 m-radius intersection taken at 22 km/h asks 3-4 m/s² of lateral acceleration and can saturate the steering. At 12 the turn slows further, to about 12-17 km/h depending on the model curvature and route shape.

It is not an automatically safe minimum either; the driver still checks following traffic and the road.

### `TurnSpeedControlMode`

| Value | Vision curve | Route turn |
|---:|---:|---:|
| `0` | Off | Off |
| `1` | On | Off |
| `2` | On | Near the turn point |
| `3` | On | Always included as a candidate |
| `4` | Off | Always included as a candidate |

In mode 2, route-turn speed enters only when turn distance is roughly between -500 m and +500 m, so a sharp curve without a turn instruction is braked by vision alone. Mode 3 uses vision and the route together all the time (the former mode 3 dropped vision and used the route alone; that is now mode 4). Modes 3 and 4 always include the route speed, which can cause unexpected slowing when route data is inaccurate.

> [!IMPORTANT]
> Mode `0` does not disable every model-derived speed function. `ApplyModelSpeed` changes cruise set speed separately.

### `MapTurnSpeedFactor`

Route-turn braking uses the remaining distance and the difference between current and target speed. Large speed reductions allow up to two extra seconds beyond the original two seconds. This extra lead tapers near the bend to keep the low-speed hold from extending upstream. The allowance drops to zero at the target speed. It no longer copies a low speed from a fixed five-second lookahead, and there is no separate time setting. This calculation applies only to route-turn candidates, not camera, bump or stock CAN curve calculations.

Compact sharp turns also use a shorter geometry window to avoid flattening them into broad curves. For route turns, holding the accelerator overrides the limit; releasing it resumes the current route ceiling. Road-limit, camera and bump pedal-override policies remain unchanged.

Small isolated kinks are checked against heading changes over a wider section to reduce excessive slowing. Sustained curves, S-bends and U-turns are distinguished separately; this cannot identify every map error. Braking uses the remaining distance to the curve and `AutoNaviSpeedDecelRate`, with a speed-dependent forward horizon bounded to 300–800 m.

Once the curve is behind the vehicle on a straight, its old limit is not retained. With no further curve or other slowing constraint, the vehicle can accelerate toward the set speed through the existing longitudinal controller.

    route-turn candidate = route speed × factor / 100

80% lowers the received value; 100% keeps it; 120% raises it. `AutoCurveSpeedLowerLimit` is then applied as the floor. Valid supported route-speed input is required.

### `ApplyModelSpeed`

This is not curve-only. It applies the driving model's `desiredVelocity` to cruise set speed:

    applied model speed = desiredVelocity × abs(setting) / 100
    effective ceiling = min(applied model speed, road limit × 110%)

| Value | Current behavior |
|---:|---|
| `0` | Disabled |
| Positive | Raise set speed to the ceiling only when currently below it |
| Negative | Directly overwrite set speed with the calculated ceiling |

> [!WARNING]
> A negative value is a strong continuous overwrite, not a “deceleration only” switch. Without a valid road limit, the ceiling can become zero. Leave it at `0` unless you fully understand the input path and behavior.

For isolated tuning, start with mode 1 and `ApplyModelSpeed=0`; adjust the curve factor, then the floor, and then check route-turn control. Test `ApplyModelSpeed` separately because it changes cruise set speed.

<a id="traffic-light"></a>
## 5. Traffic-light detection

This uses the model's predicted path end and future speed changes, together with incoming signal events. It is not a simple direct camera color reader.

### `TrafficLightDetectMode`

| Value | Intended behavior | Current-code note |
|---:|---|---|
| `0` | Disabled | Detection state forced off |
| `1` | Detect stops only | Blocks automatic departure from a complete stop |
| `2` | Detect stop and go | May transition to departure on a green decision |

> [!IMPORTANT]
> While decelerating, mode `1` still has a branch that can cancel the stop plan after a green decision. It cannot be interpreted as “never use any departure judgment.”

Detection is disabled or limited in high-speed driving mode (`MyDrivingMode=4`), above roughly 20 degrees of steering angle, when the model lacks stop-path confidence, during selected strong-deceleration conditions, or when a lead is ahead of the stop target.

<a id="model-v-signal-decel"></a>

### Model Speed Deceleration Assist (Trial) `ModelVSignalDecel`

**For closed-course trials on any vehicle with openpilot longitudinal control.** Stock cruise alone and passive mode do not support this feature. Valid forward signal tracking and camera calibration are required. Existing Tesla traffic stop control and its warnings take priority. Under Driving → Speed & Decel → Traffic Light, select Signal Assistance Mode 2 and traffic light detection 1 or 2, then enable the separate switch. It defaults to off and remembers your choice across drives and restarts. It cannot detect the boundary of a closed course, so switch it off before entering public roads. Backups and profiles exclude this switch.

- In D with normal ACC at 25 to under 82 km/h, a forward red light, a bend and predicted slowing must coincide for at least 0.5 seconds. Relative to its current speed estimate, the model must predict a drop of at least 4 km/h at three seconds and 8 km/h at five seconds.
- A bend requires a predicted path endpoint at least 5 m off center or an absolute yaw rate above 1.5 degrees per second. The trial cannot start on a straight approach. A steering angle of 50 degrees or more in either direction or a lead within 50 m prevents assistance.
- The acceleration cap moves toward −0.5 m/s² at 0.25 m/s² per second. The extra reduction is limited to 0.5 m/s² below the original target. Stronger braking, the cruise setting and stop or departure decisions are preserved.
- Assistance ends after at most three seconds, or earlier on pedal input, turn indication, lost red evidence, conflicting green or normal red-light preparation. A green observation at least ten seconds after release is required before a new red approach can qualify.

A red light for another lane can trigger unwanted slowing, or the system may miss a light. Normal control may accelerate again after release. Brake whenever needed without waiting for assistance.

### `TrafficStopDistanceAdjust`

The stored value is divided by 100 and added to the stop-obstacle position in meters:

| Stored value | Adjustment | Direction |
|---:|---:|---|
| `-200` | -2.0 m | Stop earlier/farther from the line |
| `-150` | -1.5 m | Initial Params value |
| `0` | 0 m | Model position |
| `100` | +1.0 m | Stop later/closer to the line |

Near a complete stop, the current code uses a fixed -2.0 m instead of the user value, so the final position may not exactly match the setting.

There is one vehicle-relative exception. During an E2E stop with no active `leadOne`, a high-probability, low-speed camera-model vehicle must remain 0–3 m ahead of the planned stop endpoint for five frames (about 0.25 s). For that stop only, the planner uses a +2.0 m virtual-obstacle offset instead of the signal adjustment, allowing the MPC to preserve `StopDistanceCarrot` from the inferred vehicle position. It does not create an SCC/radar object or promote `leadOne`; if confirmation fails, the existing signal-stop and fixed -2.0 m behavior remain unchanged.

Adjust by 100 (1 m) at a time under comparable no-lead signal stops, because the automatic vehicle-relative correction can take priority when a stopped vehicle is present. If false signal detection is the problem, diagnose the mode/model decision instead of the distance offset.

## Quick troubleshooting

| Symptom | Check first |
|---|---|
| Slowing starts too late for a camera | Event distance → lower `DecelRate` → raise `CtrlEnd` |
| Camera target is unexpected | Received limit, `SafetyFactor`, other lower candidates |
| No response to a changed road limit | Valid limit, auto-increase setting, adjust dependency |
| Cruise starts at the road limit when engaged | `AutoRoadSpeedOnEngage` |
| No speed-bump slowing | Mode 2+, event type, road category |
| Curve slowing on a straight road | Which of vision, route, or model selected the minimum |
| Slowing with turn mode 0 | Future-model speed, applied-model speed, separate ATC |
| Unwanted traffic-light stop/go | Detection mode, driving mode, model decision |

Automatic CAN diagnostic logs are generated only when currently received vehicle or radar state from the present onroad session reports an actual error. CAN timeouts from the previous drive's shutdown are not used, and capture occurs five seconds after detection to include the immediate aftermath. When investigating a speed or deceleration issue, upload the affected drive from Carrot Web even if no automatic diagnostic log was generated.

## Code references

- Event/limit/bump/turn candidate selection: `openpilot/selfdrive/carrot/carrot_serv.py`
- Vision-curve speed: `openpilot/selfdrive/carrot/carrot_man.py`
- Future-model speed: `openpilot/selfdrive/controls/lib/desire_helper.py`
- Automatic road/model set speed: `openpilot/selfdrive/car/cruise.py`
- Traffic-stop state and adjustment: `openpilot/selfdrive/carrot/carrot_functions.py`
- Traffic-stop MPC: `openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py`
- Setting ranges/defaults: `openpilot/selfdrive/carrot_settings.json`, `openpilot/common/params_keys.h`

[Back to Understanding Settings](settings.md)
# Naver test-branch camera lifetime

When Naver supplies no valid road speed limit, LIMIT shows `--`, not the initial 30 or a previous navigator's value. A camera enforcement limit is not substituted for a road limit; valid cameras retain their CAM display and deceleration. Model/road-based automatic cruise-set-speed adjustment that depends on the road limit is skipped while that limit is unknown, preserving the current set speed. This does not mean Naver road-limit mapping is complete.

Disabling a safety type takes effect on an already cached event immediately.
Re-enabling waits for a fresh safety update; it does not restore old distance.

The existing status area displays `NAVER` / `TMAP` for the guidance owner.
Reduction labels identify the actual provider: `N bump`, `T route`, or
`HDA cam`, for example. A brief TCP disconnection does not remove the owner
before its lease expires; explicit stop/arrival does. `vNAVI` means vehicle
navigation availability, not Naver guidance. Older recordings retain legacy labels.

Naver route coordinates feed the same curve-speed and accelerator override
controller as Tmap. The current curve-control settings and brake/reset rules
apply. Identical geometry does not restart route progress. A route received
less than 5 seconds before the first guidance start may be adopted; a route
received after a terminal session is not carried into a new session. If no
fresh route arrives after restarting guidance, restart the map app and capture
the next trip. This is test-branch behavior, not verified real-curve acceptance.

Navigation ownership and the safety provider are separate. While Tmap or Naver
guidance remains connected, a valid external camera/bump takes priority; when
that safety item is absent, stale or passed, enabled vehicle/HDA candidates may
be used without ending guidance. Vehicle capabilities vary by car; HDA fallback
does not invent bump data. Existing rear-camera hold and external bump release
distance are preserved. Identical Naver safety heartbeats do not restart a
consumed distance or freshness timer. A new safety revision can replace it.
