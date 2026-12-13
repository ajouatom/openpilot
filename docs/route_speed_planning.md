# Navigation route speed planning

The route candidate is a current speed ceiling delivered to the existing
longitudinal controller. It is not a turn target with a distance attached:
holding that ceiling low far before a turn also makes the controller slow early.

The previous implementation attached an 80 m forward curvature estimate to
the beginning of its support window, then read the minimum braking-profile
speed up to five seconds ahead. These two advances could place the lowest turn
speed tens of metres before its physical location.

## Geometry and approach

`RouteGeometry.speeds` anchors curvature at the middle support point. It caches
original heading changes to discard a passed bend when the next 80 m are
straight. The first 40 m of a trimmed route have insufficient past support and
retain a conservative one-sided estimate. Small isolated kink relaxation,
absolute heading variation for S-bends/U-turns and bounded endpoint support
remain in place. Geometry sampling adds bounded context; it does not extend
the supplied speed-planning horizon or extrapolate the destination.

The user's factor and minimum speed first define physical curve targets `t`
in m/s. For each target at distance `d`, with configured deceleration `a`:

```
T = clip((v_ego - t) / a, 0, 4 seconds)
B = min(T, 2 seconds)
near_distance = d - 0.5 * max(d - t*B, 0)
limit(d, T) = sqrt(t² + (a*T)² + 2*a*d) - a*T
u = max(t, limit(d, T), limit(near_distance, B))
route ceiling = min(u for all current and future constraints)
```

This inverts `d = (u² - t²)/(2*a) + u*T`. The extra lead beyond the first
two seconds can use at most half of the distance remaining before the
original target-speed plateau. A small speed gap uses only the original
allowance. An already slow vehicle has no additional reserve. The reserve
does not demand a speed below the curve target. At a 20 km/h target, even the
maximum response reserve alone reaches that target only within about 11 m,
rather than moving it upstream by five seconds of current-speed travel.
Geometry support, GPS error and other constraints still affect actual timing.

Compact turns additionally use a centred 40 m circumcircle estimate, with a
30–45 degree chord-heading gate that progressively enables the tighter result.
Both support points must exist in the received route. Small map kinks keep
the broad-window treatment; original future vertices still release passed
bends. There is no fixed lookahead shift.

For the `route` source, the accelerator floor now exists only while the pedal
is held. Releasing it resumes the current route ceiling, including the next
bend. Other sources retain their existing override policies. The longitudinal
controller continues to apply its acceleration and jerk limits.

The response budget is a bounded approximation, not an identified model of
MPC or actuators. No MPC weights, camera/bump calculations, stock CAN curve
rules, ATC admission or source priority change. The factor is divided out when
returning the legacy raw candidate so `update_navi` applies it exactly once.

## Validation and limits

Regressions cover straight roads, sustained radii, isolated gentle vertices,
S-bends, U-turns, route trimming, destination support, curve exit, factor/floor
integration and different approach speeds. A separate first-order response
simulation checks sensitivity to 0.5–1.5 s speed response with acceleration and
jerk bounds; it is explicitly not the production MPC or a road test.

Recorded-input replay of 3,332 samples reproduces the original early low-speed
windows and compares revised candidates at the same positions and speeds.
For one input with 89 m TBT distance, the logged route candidate was 19 km/h
and the revised candidate is approximately 50 km/h. TBT distance is not
necessarily identical to distance along the geometry. Such replay cannot
predict the actual trajectory after changing control, nor separate map error
from true road curvature. Real driving remains to be checked.

Evening feedback reproduced two separate issues in three consecutive segments:
a latched accelerator floor hid a falling route ceiling, and an 80 m estimate
flattened a compact multi-vertex turn. Anonymous-shape regressions reproduce
both faults before the fix. At one recorded input 13 m before a right-turn TBT,
the then-revised route candidate changed from 46.7 to approximately 26.5 km/h. At the TBT
it changes from 39.5 to 18 km/h (the driver's configured minimum). These are
same-input replay results, not measured post-fix vehicle speeds.

On two subsequent fast approaches, the updated ceiling first fell below
recorded ego speed about 1.25 and 1.41 seconds earlier than the two-second
version. The comparison uses the same trajectory and speed inputs. The
actual onset of braking also depends on the active control source and MPC.
