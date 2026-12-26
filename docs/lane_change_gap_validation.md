# Lane-change following-distance control

## 2026-12-26: what the Rust planner does

The Rust planner (`rust/crates/plannerd/src/lane_change_gap.rs`) no longer uses
the departure credit that the rest of this file describes. The Python planner
still does. The credit needed a selected leadTwo and two selected leads that
never changed. In 46.9 hours of cruise on an IONIQ 5 (August to December 2026)
it opened in none of 469 changes that began behind a lead.

`Leaving` keeps the goals of that design with other means:

- Common TF, jerk and acceleration costs are not touched, so nothing can
  compound from cycle to cycle.
- Only the lead of the moment the change began is eased. It is followed by
  place and speed, because its track number often changes.
- Side cars still never become braking obstacles. `leadLeft` or `leadRight`,
  the car ahead in the target lane, can only take relief away.
- Relief needs no proof of departure. It keeps the room that giving the change
  up needs: stop distance, 0.25 s, half a second of closing speed and the
  distance to lose that closing speed at 1 m/s². Nearer than that, the lead
  brakes the car as always. The planner expects the braking of a lead to fade,
  so this room is too short behind a lead that goes on braking gently.
- Relief holds the speed the change began with. It never asks for more.
- It is off below 50 km/h, for a lead that brakes harder than 0.5 m/s², and for
  `DynamicTFollowLC` 100 and 0. With those settings every value of the replay
  is the same as before, to the last bit (359,139 planner steps).

Closed loop: this planner and controlsd with recorded leads and a small car
model. Today's code in it repeats the recorded command within 0.006 m/s² for
drives since December and 0.021 for older ones (median). Of 383 changes behind a
lead at 50 km/h or more, 108 lost more than 2 km/h before the car was clear of
it, now 75. In 6 of all 547 changes behind a lead the car later brakes more than
0.2 m/s² harder, or comes nearer than 6 s to a collision and 0.5 s nearer than
before (worst: 0.35 m/s² harder, 4.2 s to the lead that the planner sees).

Endings made up on the recorded changes:

- Called off after 0.5 to 3 s: 2 of 2,533 brake harder or come nearer to a
  collision (by 0.29 m/s² at most), and 38 more end over 1 m and 10 % nearer to
  the old lead (8.2 m at most).
- The lead brakes gently from the start of the change to the end, and the change
  is given up after 3 s. At 0.6 m/s² and more none of 383 changes brakes harder
  or comes nearer to a collision. At 0.5 m/s² 101 do, by 0.72 m/s² at most, and
  none touches the lead. With a limit of 1 m/s² instead of 0.5, 300 did at
  0.9 m/s², by up to 0.96.
- Called off, and the lead stops at 3 or 6 m/s² at that very moment: 508 instead
  of 494 of 1,788 touch it.

No road test yet.

## The Python departure credit

The lane-change percentage no longer multiplies common TF or jerk cost.
Baseline TF and dynamic TF have separate ramp histories, preventing repeated
reduction in consecutive planner cycles. Lane-change starting/finishing also
blocks the lead-acceleration response override and ordinary dynamic TF.

## Selected-lead authority

The normally selected leadOne/leadTwo at lane-change entry form the reference pair. If either selected lead changes or disappears, additional acceleration relief stops for the rest of that maneuver. Braking uses only the currently selected leads; side radar candidates and stored entry vehicles never become additional braking obstacles.

Only selected leadTwo is supplied as the additional credit guard. Side candidate lists are never read by this tracker or used as MPC braking obstacles. Entry IDs and current IDs are exported for replay inspection. A selected-pair change latches relief off, even if the original pair returns.

The retired `side_leads` keyword is accepted only to keep an older planner
caller from terminating with `TypeError` after a partial update. Such a call
resets the tracker and returns no targets or departure credit, even if a
`secondary` argument is also present. It never converts side candidates into
selected leads. Update the complete checkout and restart to use the selected-pair
API; normal current callers retain their existing behavior.

## Departure constraints

`radar_motion/lane_change_gap.py` is shared by the vehicle planner and the NAS
radar replay. Radar yRel is left-positive; model and device-pose y are
right-positive. Integration starts in a fixed frame at lane-change entry.
Measured speed and valid livePose yaw establish actual lateral displacement.
The reconstructed old lead must stay laterally stable in that frame. This
prevents a rotating radar azimuth or a shifted model path alone from granting
departure credit.

The model must predict sustained body clearance, with a 2.5 m combined width
and margin plus an expanding 0.2 m/s uncertainty envelope. Its prediction may
not advance clearance faster than measured lateral motion. Track continuity,
actual movement and the selected pair must be confirmed. Missing pose,
invalid samples, large turns, changed primary identity, a path returning to
the old lane, blindspot warnings and a missing selected second lead revoke
credit. An apparently empty destination is not treated as verified free space.
The confidence field is a confirmation ramp, not a calibrated probability.

Before allowing credit, a 50 ms grid checks the transition for three seconds,
using the allowed maximum ego acceleration and at least 1 m/s² target braking
(or a stronger measured deceleration). The old lead must retain a stopping
buffer until clearance plus 0.35 s. The selected second lead must retain
the full TF and braking-distance margin throughout the transition. A close selected second lead and blindspot warnings deny extra credit; existing lateral
permission checks remain responsible for the lane-change decision.

MPC keeps its unmodified common TF. It receives bounded credit only on old
lead obstacle samples after clearance plus 0.35 s, ramping over 0.5 s. The cap
is the smallest of 20% of base TF, 0.25 s and 4 m. Only current leadOne/leadTwo compete with normal spacing. No extra side obstacle is constructed.
LeadTwo, traffic-stop and cruise obstacles remain in the minimum. Old CUT-OUT
and lane-change credits never stack. Original radarState and FCW trajectories
are not rewritten. The implementation does not change the MPC solver ABI.

## Settings

`DynamicTFollowLC=100` remains the default and disables extra departure credit;
normal selected-lead constraints remain enabled. Invalid/zero values disable credit.
Values below 80 have the same cap as 80, so legacy aggressive settings cannot
restore global TF reduction. Credit is disabled for TF below 0.8 s and speeds
outside 5–35 m/s. These bounds are conservative implementation choices, not
experimentally established optimal driver preferences.

At 15 m/s and base TF 1.3 s, fully confirmed, otherwise eligible forecasts have
these maximum credits (actual credit may be zero):

| Setting | Time equivalent | Distance |
|---|---:|---:|
| 100 | 0 s | 0 m |
| 95 | 0.065 s | 0.975 m |
| 90 | 0.130 s | 1.950 m |
| 80 or below | 0.250 s | 3.750 m |

Use 100 for the initial road baseline. A single-step decrease is an optional
later comfort adjustment after comparing recorded maneuvers. Synthetic tests
cannot establish that 90 or another value is best for a particular driver.

## Verification and limits

Focused tests cover mirrored maneuvers, path-only movement, yaw-only azimuth,
aborted/re-entering paths, sensor loss, changed tracks, stopping/closing leads,
selected-pair changes and roadside candidate exclusion, invalid settings, TF recurrence and production
MPC parameter assembly with a recording solver. The NAS adapter recalculates
the same tracker and exports `selection.lane_change_gap`; source fingerprints
include this module and invalidate old visual/web replay caches. It preserves
raw model and device-pose coordinates independently of radar display frames.

Windows TF tests substitute only unavailable Params storage, platform hardware
and UI event services. MPC assembly tests execute production update code with
a recording solver; they do not establish the closed-loop vehicle response or
represent an execution of compiled acados. No road test or safety guarantee is
claimed. Replay verifies sensor interpretation on recorded trajectories; ego
and other road users can react differently under changed control.

## 2026-09-09 roadside-braking regression

The previous implementation incorrectly folded unverified side candidates into
the MPC lead1 obstacle column, even when both selected leads were absent and
DynamicTFollowLC was 100. Recorded returns about five metres to the right with
near-zero speed caused transient braking requests. That insertion is removed.
Regression tests verify that these values cannot affect MPC inputs, that the
planner adapter never reads side lists, and that entry-pair changes revoke credit.
Replay/parameter reconstruction is not a closed-loop or compiled-solver road test.
