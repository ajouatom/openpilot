# Cruise coasting margin

`CruiseCoastingPercent` defaults to 0, ranges from 0 to 10%, and uses one-percent
steps. Zero preserves the existing longitudinal output. The setting does not
raise cruise/MPC speed targets, change SCC modes, or add propulsion commands.

## Why a zero request is not coasting

The IONIQ 5 PE follows `aReqValue` whatever the slope is. Over 10.6 h of cruise a
request of 0 gave -0.02 m/s2 on grades steeper than -3 % and -0.07 on the level:
the car holds its speed, downhill by regeneration (-10 Nm and -4.7 kW on the OBD
port at grades below -4.5 %). It rolls freely, with the motor at zero torque, at

    -9.81 sin(pitch) - (0.147 + 0.000205 v^2)   m/s2

(3,811 OBD samples of motor torque against aEgo and the road pitch, 0.08 rms).
Until 2026-12-25 the relief only raised a negative command to 0 above the set
speed. Cruise holds this car 0.3 to 1.2 % below the set speed, so the car never
got there downhill, and a 0 command would not have let it gain speed.

## Control policy

`plannerd` publishes `cruiseCoastingTarget` (physical m/s) while only the set
speed asks for less speed: the car may roll back to it. Zero leaves the planner's
command alone. `cruiseCoastingPercent` is how much over it the car may gain now,
0 to the setting, in whole percent.

Both need openpilot longitudinal control, ACC rather than blended mode, a solved
plan, valid current inputs, no pedal, no stop, no FCW, no force-deceleration, no
soft hold, no CarrotCruise, and a set speed above 10 km/h. The plan source must be
cruise and no cut-in candidate, economy target or navigation speed may be in
force. After a lower set speed the car first brakes to it as before.

To roll back, the set gap to both leads must still be there after 6 s at the
present speed. To gain speed it must still be there after 12 s at the ceiling, and
no curve, turn guidance or lane change may be in the way. The permission must
hold for one second; a lead that shows for less than a second does not start that
second again.

The ceiling is the set speed plus the setting. A camera, section, bump, curve or
school-zone cap lowers it to 1 km/h under the cap, and a falling cap counts as it
will be in 3 s. A set speed within the posted limit stays within it. Above a cap
the planner brakes as before.

`longcontrol` rechecks plan age (at most 0.2 s), source, pedals, set speed,
stopping, FCW, the cut-in candidate and a lead that the plan has not seen. It then
raises the command to the free roll, never above it and at most 0.4 m/s2, and to
0.15 (ceiling - speed) near the ceiling. Without room above the set speed the car
returns with the free roll or -0.15 m/s2, whichever is lower. Braking below the set
speed is not for the set speed and stays. Without a road pitch from the last 0.2 s,
and on brands other than Hyundai, the free roll counts as 0: the speed is held, as
before.

Added relief increases at no more than 0.5 m/s^3. A veto discards it at once.
During relief the PID integral is frozen at its previous value.

The approach was informed by the historical
[Twilsonco GM output-stage coasting implementation](https://github.com/prodigz/openpilot-twilsonco-archive/blob/f1660891c8e364b11f9518f1a907b33f4c615885/selfdrive/car/gm/carcontroller.py#L238-L258).
The implementation here is separate: GM ZERO_GAS cannot be treated as equivalent
to a Hyundai SCC zero-acceleration request.

## Validation of the free roll (2026-12-25)

A closed loop of the production planner (long MPC) and `longcontrol` with a car
model fitted to the logs replays 132 recorded drives (34.3 h of cruise). With the
code as it was it gives the recorded plan back within 0.003 m/s2 (median; 90 %
within 0.04) on the drives since 12-10. With 10 % the car gets more than 1 km/h faster
than with that code 2.4 times an hour (median 2.7 km/h, 13 s). Of 135 downhill
stretches that it held at the set speed with regeneration, 59 now get at least half
of the possible roll. Seven
releases (0.2 an hour) ended worse than before: five with a harder command later,
the hardest -1.1 instead of -0.1 m/s2 at a speed-bump cap, and two 4 to 5 m closer
to a car that had just come in. One was over a navigation cap for longer, none
newly over the posted limit. Not driven yet.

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
