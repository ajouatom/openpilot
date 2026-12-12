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
T = clip((v_ego - t) / a, 0, 2 seconds)
u = max(t, sqrt(t² + (a*T)² + 2*a*d) - a*T)
route ceiling = min(u for all current and future constraints)
```

This inverts `d = (u² - t²)/(2*a) + u*T`. A large speed difference reserves
response time; an already slow vehicle has no additional reserve. The reserve
does not demand a speed below the curve target. At a 20 km/h target, even the
maximum response reserve alone reaches that target only within about 11 m,
rather than moving it upstream by five seconds of current-speed travel.
Geometry support, GPS error and other constraints still affect actual timing.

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
