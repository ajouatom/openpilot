# Cruise coasting margin

`CruiseCoastingPercent` defaults to 0, ranges from 0 to 10%, and uses one-percent
steps. Zero preserves the existing longitudinal output. The setting has two parts:
the controller eases braking just over the set speed (the control policy below), and
the planner lets the car roll downhill within the posted limit. Only the second one
raises the MPC's cruise speed. Neither changes SCC modes.

## Control policy

The longitudinal planner publishes `cruiseCoastingTarget` (physical m/s; zero
means ineligible) and `cruiseCoastingPercent`. It retains a fixed reference only
after the unmodified cruise target and eligibility have remained stable for one
second. Display-speed calibration is applied consistently with the existing MPC
target. A set-speed change resets permission immediately; small calibration
noise cannot ratchet the reference upward. After the set speed is lowered (a
button, or the road limit through `AutoRoadSpeedAdjust`), there is no permission
until the car is down at the new target: a car ahead, a navigation cap or a pedal
in between does not end that. Raising the set speed
above the car ends it, and so does a cruise restart.

Permission requires openpilot longitudinal control, ACC rather than blended
mode, a solved cruise-source plan, valid current inputs, and a reference above
10 km/h. Both lead slots and the cut-in candidate must be absent. The cruise
source enum represents the first MPC obstacle node and is not sufficient proof
that a lead cannot request braking later in the horizon. This initial policy
deliberately leaves all detected-lead scenarios on the original controller.

Camera, speed-bump, section/school-zone and other navigation caps are checked
independently of the MPC source label: navigation targets are folded into the
cruise target upstream. Any external cap at or below the full coasting ceiling
blocks relief, including a cap above the original set speed. A previously seen
but stale navigation publisher also blocks permission. Signal-stop states block
relief before the low-speed `shouldStop` flag becomes true. Force-deceleration,
FCW, pedals, turn limiting, ATC, lane changes, reset/engagement, soft hold, economy
target increases, and the existing CarrotCruise mode also block permission.

`longcontrol` rechecks plan age (at most 0.2 s), source, pedals, set speed, both
leads/cut-in candidate, stopping, FCW and acceleration limits. The permitted band
is strictly above the fixed reference and below reference times (1 + percent/100).
Brake relief uses smoothstep ramps over the first 10% and final 40% of the band.
In the middle, a negative PID output can reach zero. The final 40% progressively
restores the ordinary negative output. Positive PID outputs retain their normal
path and are never increased by this feature.

Added relief increases at no more than 0.5 m/s^3. The speed envelope can restore
braking sooner, and a safety/target/input veto discards relief immediately; no
coasting comfort ramp delays requested camera, bump, lead or signal braking.
During suppressed negative output the PID integral is frozen at its previous
value. It is neither accumulated against a blocked actuator nor initialized to
an artificial positive value. P/feedforward continue to reflect the normal plan.
This does not promise a bounded jerk on a safety veto or a hard actual-speed
ceiling. Existing downstream vehicle jerk handling remains in effect.

## Rolling downhill

An acceleration request of 0 holds the speed, downhill with regeneration, so the
relief above does not let the car roll. `plannerd/src/downhill.rs` therefore raises
the MPC's cruise speed to the ceiling and caps its acceleration at that of a car
without motor or brake torque (the slope less the road drag, at most 0.4 m/s^2).
Stops, curves and cars that appear keep the MPC's full braking.

- Ceiling: the set speed times (1 + percent/100), but 1 km/h under the posted limit
  and under every navigation cap. A set speed at or over the posted limit gains
  nothing. When a cap comes down, the car starts back before the cap
  reaches it, but only once the cap is under the posted limit.
- The posted limit (`carrotMan.nRoadLimitSpeed`) counts only while somebody gives it:
  a connected navigation app, or `carState.speedLimit` above 0. carrot-man keeps the
  last road's value otherwise, and then the car does not roll.
- It starts at the set speed, after one second with a free road. Any lead, a cut-in
  candidate, a blinker, a lane change, ATC or a curve ends the gain, and the car
  comes back to the set speed as it rolls or at 0.15 m/s^2 (0.25 over the ceiling). A
  pedal, a stop, a lower set speed or another owner of the speed ends it at once.
- While the car rolls, `cruiseCoastingTarget` is the MPC's cruise speed and
  `cruiseCoastingPercent` is 0, so that the controller does not ease the way back.
- However the roll ends, the controller's relief stays off until the car is back at the
  set speed. It would hold the car above it, also over a posted limit that came down.
- The road drag is that of an IONIQ 5 PE. Measure another car's before it uses this.

Closed loop with the real planner and controller, the recorded drives and a car
model, at 10 % (2026-12-26, not driven): in 37.6 h of cruise the car rolls at 4 of
157 downhill places where the shipped code holds it, and in 7.5 h that were driven by
hand at 1 of 129. No place brakes harder, comes closer to a car or passes a limit by
more. At 143 of the 157 the set speed was already at or over the posted limit.

The approach was informed by the historical
[Twilsonco GM output-stage coasting implementation](https://github.com/prodigz/openpilot-twilsonco-archive/blob/f1660891c8e364b11f9518f1a907b33f4c615885/selfdrive/car/gm/carcontroller.py#L238-L258).
The implementation here is separate: GM ZERO_GAS cannot be treated as equivalent
to a Hyundai SCC zero-acceleration request. Actual regeneration at zero request
and ride quality require vehicle validation.

## Validation and scope

Windows focused tests exercise production longcontrol/PID, the production
planner permission method (without importing native MPC), Cap'n Proto defaults
and round trips, and the speed-envelope helper. Cases cover:

- 600-cycle exact legacy-output/integral comparisons at 0% on Hyundai, GM and
  Toyota tuning paths, including parameter refreshes;
- continuous speed-band boundaries, limited brake release, no added positive
  acceleration, integral freeze, stale/missing metadata, live disable and target
  changes;
- camera/bump/HDA/section/school/ATC/curve/route caps while the MPC source still
  reads cruise; distant signal stopping before `shouldStop`; current leads and
  cut-in candidates; input and solver vetoes;
- existing stopping and lead-preview regression tests.

On 2026-09-24, the focused control suite passed 436 tests, the settings-schema
suite passed 44, the Wiki generator/validator suite passed 25, and the focused
web catalog/risk suite passed 12. Ruff, Python compilation, the user-docs check
and generated Wiki Markdown validation passed. The schema suite's pre-existing
radar-menu expectation was updated to include the already-shipped RadarTrackFlip
setting; radar behavior was not changed.

The full native MPC and vehicle CAN/SCC response have not been exercised by these
desktop tests. No driving validation or elimination of regenerative braking is
claimed. The MPC solver, radar detection/selection, navigation speed computation,
stopping thresholds and existing CarrotCruiseDecel controller remain unchanged.
The added longitudinal metadata does not change radar replay inputs or results.

User guides: [Korean](user/ko/cruise-gap.md#carrot-cruise),
[English](user/en/cruise-gap.md#carrot-cruise). The generated settings Wiki uses
the same catalog and separately reviewed manual descriptions.
