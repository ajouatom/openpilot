# Cruise coasting margin

`CruiseCoastingPercent` defaults to 0, ranges from 0 to 10%, and uses one-percent
steps. Zero preserves the existing longitudinal output. With a margin the MPC gets
a higher cruise speed while the car rolls downhill, and no more acceleration than
the car has with neither motor nor brakes. SCC modes do not change.

## Why a zero request is not coasting

The IONIQ 5 PE follows `aReqValue` whatever the slope is. Over 10.6 h of cruise a
request of 0 gave -0.02 m/s2 on grades steeper than -3 % and -0.07 on the level:
the car holds its speed, downhill by regeneration (-10 Nm and -4.7 kW on the OBD
port at grades below -4.5 %). It rolls freely, with the motor at zero torque, at

    -9.81 sin(pitch) - (0.147 + 0.000205 v^2)   m/s2

(3,811 OBD samples of motor torque against aEgo and the road pitch, 0.08 rms).
Until 2026-12-25 `longcontrol` only raised a negative command to 0 above the set
speed. Cruise holds this car 0.3 to 1.2 % below the set speed, so the car never
got there downhill, and a 0 command would not have let it gain speed.

## Control policy

It is all in `plannerd` (`coasting.rs`). Only the cruise speed and the acceleration
limit of the MPC change, so cars ahead, stops and curves keep their full braking.
`longcontrol` no longer eases commands. `cruiseCoastingTarget` logs the cruise speed
that the MPC gets while the car rolls, else 0.

Rolling needs openpilot longitudinal control, ACC rather than blended mode, a solved
plan, valid current inputs, no pedal, no stop, no FCW, no force-deceleration, no soft
hold, no CarrotCruise, a set speed above 10 km/h, and no lower speed in force
(navigation, economy control, a signal). After a lower set speed the car first
brakes to it as before.

The car gains speed when the slope speeds it up by itself: the MPC gets the ceiling
as its cruise speed and the free roll as its acceleration limit, 0.4 m/s2 at most.
The set gap to both leads must still be there after 12 s at the ceiling. A cut-in, a
curve that leaves less than 0.4 m/s2, turn guidance and a lane change allow no gain.
This must hold for one second; a lead that shows for less than a second does not
start that second again.

The ceiling is the set speed plus the setting. A camera, section, bump, curve or
school-zone cap lowers it to 1 km/h under the cap. Ahead of a cap that comes down
the car is back at the set speed 4 s before the cap is. A set speed within the posted
limit stays within it.

When it may not gain any more, the cruise speed for the MPC goes back from the
present speed to the set speed as the car rolls, or at 0.15 m/s2 downhill, 0.25 for a
cap that comes down. The road pitch is `carControl.orientationNED`; without it the car
does not gain speed.

The approach was informed by the historical
[Twilsonco GM output-stage coasting implementation](https://github.com/prodigz/openpilot-twilsonco-archive/blob/f1660891c8e364b11f9518f1a907b33f4c615885/selfdrive/car/gm/carcontroller.py#L238-L258).
The implementation here is separate: GM ZERO_GAS cannot be treated as equivalent
to a Hyundai SCC zero-acceleration request.

## Validation of the free roll (2026-12-25)

A closed loop of the production planner (long MPC) and `longcontrol` with a car
model fitted to the logs replays 132 recorded drives (34.3 h of cruise). With the
code as it was it gives the recorded plan back within 0.003 m/s2 (median; 90 %
within 0.04) on the drives since 12-10. With 10 % the car gets more than 1 km/h faster
than with that code 2.6 times an hour (median 2.7 km/h, 14 s). Of 135 downhill
stretches that it held at the set speed with regeneration, 59 now get at least half
of the possible roll. Eight releases (0.23 an hour) ended worse than before: a
harder command later (seven, by 0.2 to 0.4 m/s2) or 6 to 14 m closer to a car that
came in later (four). None was further over a navigation cap or newly over the posted
limit. With the road pitch 0.01 rad too far downhill it is 0.41 an hour.

A first version raised the command in `longcontrol` instead. On stretches that the
driver drove by hand it gave brake pulses of up to -1.4 m/s2 whenever a far lead
flickered, 3.7 harmful releases an hour against 1.4 now. Not driven yet.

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

These desktop tests cover the Python implementation of the earlier policy and did
not exercise the full native MPC or the vehicle CAN/SCC response. The MPC solver, radar detection/selection, navigation speed computation,
stopping thresholds and existing CarrotCruiseDecel controller remain unchanged.
The added longitudinal metadata does not change radar replay inputs or results.

User guides: [Korean](user/ko/cruise-gap.md#carrot-cruise),
[English](user/en/cruise-gap.md#carrot-cruise). The generated settings Wiki uses
the same catalog and separately reviewed manual descriptions.
