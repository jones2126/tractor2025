# First corridor stop: waypoint geometry and recovery

Review December 2, 2026. **DRAFT - UNTESTED IN THE FIELD diagnostic replay only.**
The original route, controller, firmware, safety checks and field authorization are unchanged.

## Finding

Al's hypothesis is supported in a specific way: the ordered mission contains an
**instantaneous 180-degree direction reversal at file waypoint1908 (zero-based
index1907), progress380.856855m**, with positive1.0m/s and a2.0m arc-length
lookahead. A forward-moving tractor cannot exactly follow this same-point cusp
with any finite smooth turning radius. It is not merely a normal circle whose
radius is a little too small. This is a route-geometry defect for exact forward
tracking, not an isolated GNSS degradation event.

After the cusp, **61 consecutive mirrored waypoint pairs** coincide within2mm,
retracing approximately12.2m of the incoming path in reverse order. The mission
does not include the forward turnaround needed to connect those directions.
This is derived from waypoint coordinates, not just a discontinuity in stored yaw.

## Radius comparison

| Quantity | Result | Meaning |
|---|---:|---|
| Nearby non-cusp 3-point route radius, progress378–383m | min1.938 / median1.993 / max3.175m | Local smooth curvature; not cusp feasibility |
| Circle through three nearby incoming-arc points | 1.998m | Approximate2m planned arc |
| Observed November19 hard-left antenna paths | 1.174–1.226m | Historical evidence, not a commissioned planning minimum |
| Observed November19 hard-right antenna paths | 1.067–1.079m | Same reference/clearance limitations |
| Cusp at WP1908 | No finite continuous forward radius | Exact route must change or require a separately supported maneuver |

The ordinary2m arcs are wider than the observed hard-turn antenna paths. That
alone does not certify driveability at1m/s, actuator response or whole-vehicle
clearance. It does show why describing this simply as “the whole turn radius
was too tight” misses the more serious reversal.

## What Pure Pursuit encountered

The controller looks2m ahead **along route arc length**. Across an out-and-back
cusp, a point2m later along the route can be physically very close to, or behind,
the tractor. The actual target chord therefore collapses even while configured
lookahead remains2m. The pursuit construction is curvature=2*lateral/chord².
It requests a very tight curve as the chord shrinks, then the steering clamp
limits the proposal. Stored target yaw is not used by compute_steering; target
coordinates and current heading determine the proposal.

| Recorded time Eastern | Target chord | Target forward component | Pursuit radius before clamp | Steer proposal | Route CTE / lookahead error |
|---|---:|---:|---:|---:|---:|
|12:35:49.845|0.274m|+0.074m|0.142m|+1.000|0.256 / 0.263m|
|12:35:50.045|0.414m|-0.333m (behind)|0.348m|+1.000|0.273 / 0.246m|
|12:35:51.046|1.977m|-1.737m (behind)|2.071m|+0.883|0.096 / 0.944m|
|12:35:51.998|2.692m|-1.568m (behind)|1.656m|+1.000|0.980 / 2.188m|

Times in this table are selected recorded pursuit snapshots, not interpolated
claims about exact actuator response. Bridge's first actual Pause was
**12:35:51.995**. Around the tightest sampled demand, steering target was885
while feedback was687 and PWM198: the actuator was responding, but it could
not realize an instantaneous heading reversal. This does not independently
diagnose actuator failure or prove a different controller would complete the turn.

The nominal clamped bicycle radius is about1.768m from wheelbase1.27m and
max-steer0.623rad. This is a controller model, not an experimentally calibrated
rear-axle radius. Historical measured radii belong to the GNSS antenna; do not
equate the two reference points or use either as full deck/tractor clearance.

## Stop and recovery

The bridge stopped on legacy **abs(lookahead lateral error)>2m**, while RTK
position and GNSS heading were confirmed. True route-distance CTE at the joined
stop snapshot was0.980m, not2.188m. During coast-down/Pause it later reached
roughly1.54m; controller proposals continued even though bridge output was Pause.

Actual AUTO resumed **12:59:51.693**, consistent with Al seeing AUTO around
12:59:54. At snapshot12:59:51.716 heading316.5°, target forward1.992m,
routeCTE0.548m and lookahead error1.455m. At12:59:54.019 heading264.4°,
routeCTE0.048m and lookahead error0.279m. Manual repositioning put the tractor
on the outgoing side with a usable forward target. It did not demonstrate a
successful forward AUTO traversal of the original same-point cusp.

The November11 report also ended at progress380.857m/waypoint index1917 and
recorded corridor interruptions. This is corroborating repeated location evidence;
this review does not reclassify every November11 raw stop.

## How to use the replay

Open replay_20261202_first_corridor_turn.html offline. It starts eight seconds
before the first stop. Use **Approach stop** and **AUTO recovery** to avoid
watching the entire24-minute wait. Window Whole event retains the full interval.
Play1x/5x/10x, scrub, select events, zoom, drag to pan, follow tractor and
toggle waypoint labels/radius circles. Current target waypoint and line, target
forward/lateral components, CTE, heading, authority, steering feedback and radius
constructions are synchronized. Labels use **one-based file waypoint numbers**;
the controller log's waypoint_idx is zero-based (1917 means file waypoint1918).

Blue = incoming ordered route, orange = outgoing retrace, grey = later route;
green actual trace = AUTO, purple = Manual, muted = Pause. Orange dashed circle
is a historical left-radius scale comparison, not a proposed return maneuver.
The graph separates route-distance CTE from lookahead lateral error. Questions
can be attached to the current timestamp and downloaded locally as JSON.

## Next design review, not changes implemented

1. Treat the cusp as a route-feasibility blocker. Preserve this original mission
   and review a new, continuous forward connector with actual available space,
   obstacle evidence, antenna reference and whole-tractor swept envelope.
2. Verify target points stay ahead and required curvature/steering rates remain
   feasible through the connector. Radius-only checks can miss a collinear reversal.
3. Separately agree whether the corridor supervisor should check route-distance
   CTE, lookahead lateral error or distinct conditions. Raising/removing the legacy
   threshold alone would not repair this impossible ordered cusp.
4. Validate a revised route offline before a separately reviewed field package.
   No automatic return path, reverse capability or larger recovery window is added here.

## Provenance and verification

Captured mission is normalized-byte-identical to the current package and its
SHA256b47660b4c74d5e26ca5d9448f069fd7193c068cf62e3c0b62d5c083d9aed4d64.
Audit hash also verified. geometry_analysis.json records source hashes, all local
waypoint metrics, mirrored pairs and7436 replay samples from12:35:30–13:00:15.
The full December2 archive,107 daily hashes and seven segment manifests were
verified in the parent mission review. Raw evidence is unchanged.
Offline mock-DOM/canvas checks exercise controls,1x/5x/10x playback, pan, circle
isometry and notes export. This is not screenshot QA or a physical maneuver test.

References:
- ../20261202_assisted_boundary_auto/REPORT.md
- ../20261111_phone_outer_perimeter_replay/REPORT.md
- obsidian_vault/02-testing/20261120-hard-turn-radius-and-imu-review.md
- tractor_rpi/pure-pursuit/pure_pursuit_controller_20261022.py
