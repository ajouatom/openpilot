# Navigation route curve speeds

The route-turn candidate anticipates bends in the selected navigation polyline.
It must not retain a passed curve on the following straight. This calculation
does not alter route admission, ATC maneuvers, stock CAN curve handling, camera
or speed-bump control, CPU affinity, or longitudinal actuator limits.

## Geometry and map ambiguity

`RouteGeometry` converts coordinates and caches cumulative distance when the
selected coordinate list changes. The existing progressive nearest-segment
search still selects progress, including its protection against jumping onto a
nearby returning leg. Distance interpolation samples only the available forward
route at 10 m intervals. A first segment longer than the horizon no longer
creates a negative interpolation ratio or a false return segment.

Three points normally span 80 m. The circumcircle formula retains true constant
radius, keeping the previous estimate as a conservative bound for unequal
chords; absolute heading variation protects collinear U-turns. Near a
short route end the supported span shrinks; the endpoint is never extrapolated.

An isolated gentle kink may receive bounded relaxation when 160 m of forward
geometry is available. At least 85% of local heading variation must be concentrated
within 30 m. Absolute variation, rather than signed net rotation, distinguishes
opposing turns. Relaxation fades between 10 and 20 degrees of total variation,
and curvature can never be reduced by more than half. Sustained gentle arcs do
not qualify merely because their total heading change is small. All support is
forward, so trimming travelled points does not change this decision.

This is a heuristic for sparse map geometry, not proof that a bend is a map
error. A real small angular bend can qualify, and a genuine S-bend or an abrupt
map offset may remain limiting. Do not globally classify every low-angle path
as straight or raise all curve-speed table entries.

## Braking and release

Keep the existing radius-to-speed table and road-limit floor policy. Build the
backward profile with `v² = next_v² + 2*a*ds`, using `AutoNaviSpeedDecelRate`.
This replaces the previous speed-dependent `time_wait` accumulation. Apply the
separate five-second current-speed preview to this profile, retaining the minimum
through the preview boundary, including the current point. Passed geometry never
contributes a held speed, so the existing longitudinal controller can accelerate
after a curve if no further constraint applies.

The horizon covers braking distance plus the preview and 80 m of geometry
support, bounded to 300–800 m. Missing/short geometry cannot extend it. The
displayed path remains capped at 300 m. `MapTurnSpeedFactor` and the configured
minimum curve speed are still applied downstream, so the pre-factor braking
equation is not a guarantee of actual vehicle deceleration. The preview also
does not guarantee a five-second change in actual braking onset.

## Verification (2026-12-11)

- Analytic circles of radius 30–800 m, S-bends, hairpins, collinear reversals,
  short destinations, duplicate points, route trimming, nearest-leg selection,
  long first segments, braking-distance constraints and curve-exit release.
- Production-method integration verifies cache reuse/replacement, display
  geometry and five-second preview without advancing release.
- Four recorded route variants cover 1,139 geometry windows; all 87 windows
  whose previous raw curve speed was below 50 km/h retain or lower that limit.
- A received approximately 5 km route was replayed with fixed 100 km/h,
  1.5 m/s², factor 1 and no road-limit floor. A gentle sparse kink changed
  from about 95 to 149 km/h; this is a route candidate, not a requested vehicle
  speed or proof that the physical road supports 149 km/h.
- 605 related desktop checks passed. The parked C4 passed 604 checks; one
  existing HUD drawing test requires a graphics context and is excluded only
  from this headless native run. Native CI retains the drawing test.
- Alternating old/new production-method replay on that C4 measured median
  4.31/1.64 ms and p95 5.57/1.99 ms. These are offline wall times on the device,
  not a realtime scheduling bound or closed-loop driving validation.

Private routes and raw coordinates remain outside the repository. Vehicle
production code was not installed or restarted by this verification.
