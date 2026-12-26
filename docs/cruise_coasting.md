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
the car aims to be back at the set speed 4 s before the cap is, at 0.25 m/s2 at most.
A set speed within the posted limit stays within it. One that is already over it still
gets the whole setting, so the car then goes further over the posted limit.

When it may not gain any more, the cruise speed for the MPC goes back from the
present speed to the set speed as the car rolls, or at 0.15 m/s2 downhill, 0.25 for a
cap that comes down. The road pitch is `carControl.orientationNED`; without it the car
does not gain speed.

The approach was informed by the historical
[Twilsonco GM output-stage coasting implementation](https://github.com/prodigz/openpilot-twilsonco-archive/blob/f1660891c8e364b11f9518f1a907b33f4c615885/selfdrive/car/gm/carcontroller.py#L238-L258).
The implementation here is separate: GM ZERO_GAS cannot be treated as equivalent
to a Hyundai SCC zero-acceleration request.

## Validation of the free roll (2026-12-26)

A closed loop of the production planner (long MPC) and `longcontrol` with a car
model fitted to the logs replays the recorded drives. The slope, the navigation and
the bends are read where the simulated car is; cars ahead keep their recorded place
and time. With the code as it was it gives the recorded plan back within 0.003 m/s2
(median; 90 % within 0.034) on the drives since 12-10.

The table counts places on the road, at 10 % and against the code as it was. A
downhill place is one where that code holds the set speed with regeneration, nothing
or only a distant car is ahead, and rolling would add 1 km/h or more. Worse means,
within 30 s of the start of the roll: a command 0.2 m/s2 harder and under -0.3, 0.1 s
further inside the set gap, a TTC under 6 s and 0.5 s shorter, or 1 km/h further over
a navigation cap. The last column looks to the end of the replay window, 45 s at most.

| drives | hours | rolls at least half of what is possible | worse in 30 s | worse to the end |
|---|---|---|---|---|
| recorded cruise | 37.6 | 36 of 157 | 10 (0.27 an hour) | 9 |
| by hand, no brake pedal for 50 s, SET pressed at the start | 3.6 | 26 of 54 | 3 (0.84 an hour) | 4 |
| the same, cruise on before the start | 3.6 | 29 of 58 | 6 (1.7 an hour) | 6 |
| all other driving by hand, not used while the code was made | 4.0 | 12 of 75 | 4 (1.0 an hour) | 5 |

On 60 of the 157 places the car does not roll because the set speed is within the
posted limit, on 33 because of a bend or a cap that comes down, on 3 because of a car
ahead; on 25 it rolls less than half. It gets more than 1 km/h faster than before 1.6
times an hour (median 3.0 km/h, 17 s).

The worst place: with 131 km/h set the car rolls to 139 in 32 s, changes lanes and finds
a slower car there. It brakes at -2.36 m/s2 where it braked at -1.04, 83 m behind that
car instead of 110 m. With the car seen at the recorded distance it is -1.63. Replayed on
without a cut every 50 s it is -2.88, 61 m behind. An earlier
text looked at the first 30 s only and gave -1.50 for this place. The other nine brake
up to 0.3 m/s2 harder or come 6 to 18 m closer to a car that showed up later. At one of
them a second car cuts in 8.8 m ahead instead of 15.5 m, at 80 km/h and pulling away.

By hand the hardest is -1.24 to -1.73, and -1.65 to -2.56 (18 m closer) with cruise on
before. Most of the last one is the replay: the recorded car was 80 m further back, so
its lead shows late. Seen at the recorded distance it is -0.79 to -1.08. The counts
hardly change with that rule (10, 2, 5 and 4 in 30 s). Without the cuts 10 moments of
cruise are worse within 45 s of a roll and 16 within 95 s. After the 30 s one more place
brakes at -1.47 instead of -0.71, 68 m behind a car instead of 118 m.

After a roll on recorded cruise the car passed 38 cameras and section ends. It was at
most 0.7 km/h faster there than before and never newly over the target of the camera
(107 % of its limit with the settings of this car). By hand it was over none of 8, and
over 1 of 23 in the last set: 58.6 km/h instead of 56.8 at a 50 km/h camera with a
target of 57. One roll was up to 3.4 km/h over a target 290 to 217 m before the camera.
Of all caps passed after a roll, curves that the model sees included, the car was more
than 1 km/h further over 0 of 272, 0 of 107 and 1 of 418, the same camera.

45 places (1.2 an hour) were further over the posted limit by more than 1 km/h (median
2.7, at most 11.7), all with the set speed over it already. 23 of them were more than
20 km/h over it, 16 before. If rolling had to stay within the posted limit, 7 of the 157
places would be left. A road pitch 0.01 rad too far downhill makes 0.50 worse an hour,
and the worst place brakes at -3.20 m/s2.

A first version raised the command in `longcontrol` instead. When its permission ended,
for a far lead that flickered or a cap, the braking of the planner came through at
once: to the end of the window over 0.5 m/s2 harder than before in 4 places of the
recorded cruise, 6 by hand and 3 of the last set, against 1, 1 and 1 now. Not driven yet.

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
