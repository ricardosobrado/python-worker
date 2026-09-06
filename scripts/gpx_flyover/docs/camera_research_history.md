# GPX Flyover camera research history

This document records the engineering path from the v0.3.2 legacy camera to
the production `fold_overview_v1` physical Wide shot. It preserves the useful
conclusions from the former executable prototypes without treating rejected
experiments as supported product code.

## Physical-camera foundation (v0.4.4–v0.4.7)

**Problem:** Legacy `map.jumpTo()` consumed center, zoom, bearing, and pitch,
but did not use the geographic camera and target positions calculated by the
camera model.

**Approach:** Browser diagnostics evaluated MapLibre GL JS 4.7.1
`calculateCameraOptionsFromTo()` using deterministic Chase and Wide frames.
Initial geometry produced pitch above MapLibre's normal 60-degree limit, so a
small physical-geometry search evaluated height, rear distance, and target
look-ahead without changing production.

**Result:** The API was reliable and compatible with Playwright capture and
terrain. The selected prototype geometries were Chase 230 m high / 150 m rear /
75 m look-ahead and Wide 480 m high / 280 m rear / 150 m look-ahead. These
produced useful unclamped pitch on controlled routes. FreeCameraOptions was not
available and was not needed.

**Decision and lesson:** Accept geographic camera-to-target conversion as the
physical renderer foundation. Physical geometry becomes visually meaningful,
but renderer choice alone does not create distinct cinematic trajectories.

## Route-distance invariant smoothing (v0.4.8)

**Problem:** Fixed per-frame interpolation produced different physical lag when
the same route was rendered with different frame counts or point spacing.

**Approach:** Replace frame-count response in the prototype with the physical
response-length model:

```text
alpha = 1 - exp(-route_step_m / response_distance_m)
```

Position, altitude, and shortest-angle bearing use separate response distances.

**Result:** Camera lag and physical pitch became substantially more consistent
across approximately 10, 25, 50, and 100 metre route samples.

**Decision and lesson:** Accepted and migrated into `physical_camera/smoothing.py`.
Smoothing should be expressed in route distance, not output frames.

## Continuous route-distance model (v0.4.9–v0.4.11)

**Problem:** Point-index look-ahead changed its physical meaning with GPX point
density and video duration.

**Approach:** Build a cumulative-distance `RoutePath` with interpolated
`point_at_distance()`, meter-window bearings, and turn strength. Generate runner,
target, and center positions using physical metres.

**Result:** Target and center geometry converged across different source
spacings, and the unified trajectory remained stable across 5, 15, and 30
second sampling plans on the same route.

**Decision and lesson:** Accepted as the production route/trajectory core.
Route semantics must not be encoded as counts of resampled points.

## Curvature-aware timing (v0.4.13–v0.4.16)

**Problem:** Uniformly allocating only 60 frames across a route allowed very
large view-bearing changes at sharp turns.

**Approach:** Allocate route progress using canonical physical-view cost:

```text
segment_cost = segment_distance_m
             + weight * physical_view_bearing_change_degrees
```

Weights 0, 2.5, 5, 7.5, and 10 were compared. Higher weights made turns
smoother but accelerated straight sections more aggressively.

**Result:** Weight 5 was the best visual compromise for both Chase and Wide.

**Decision and lesson:** Accepted as the shared production curvature weight.
Timing can improve orientation continuity without altering camera geometry, but
must balance turn smoothness against route-progress consistency.

## Reversal and fold discovery (v0.4.23–v0.4.26)

**Problem:** Cross-route production validation exposed a severe Wide fold where
camera-to-target horizontal distance approached zero and view direction changed
rapidly.

**Approach:** Frame-level diagnostics isolated the local route geometry, then a
reactive target guard and continuity-aware target selection were tested.

**Result:** Target-only guards could avoid the smallest separation but did not
reliably solve orientation continuity or composition through the complete fold.

**Decision and lesson:** Rejected as the production solution. A severe fold is
an event requiring planned camera treatment, not merely a bad target coordinate
to clamp after it occurs.

## Predictive reversal detection and targets (v0.4.27–v0.4.28)

**Problem:** Reactive protection began too late because the problematic target
geometry was already developing before the minimum-distance frame.

**Approach:** Predict future camera/target convergence and route reversal using
physical-distance horizons, then transition toward alternate route targets.

**Result:** Prediction provided useful early warning, but predictive target
transitions could still drift away from the runner and did not guarantee a
cinematic composition.

**Decision and lesson:** The predictive measurements informed the eventual
detector, while predictive target substitution was rejected. Detection and shot
planning should be separate concerns.

## Stateful and risk-gated orientation (v0.4.29–v0.4.33)

**Problem:** Direct physical targets could create an abrupt bearing reversal.

**Approach:** Maintain independent view bearing/pitch state, activate it only in
a predicted risk window, cap angular rates, and reconstruct a geographic target
from the controlled orientation. Recovery response, rate caps, release
tolerances, and a Wide active pitch floor were evaluated.

**Result:** The risk-gated controller reduced the worst Wide view-bearing step
from about 51 degrees to about 24 degrees and removed near-zero target distance.
However, early recovery remained long, off-route target deviation reached about
622 metres, and pitch fell close to top-down before the active pitch-floor work.
A faster recovery candidate reduced the duration and deviation but retained
composition concerns.

**Decision and lesson:** Rejected as the final production shot. Rate-limited
orientation can improve continuity, but smooth motion is not sufficient when
the subject and route leave the composition.

## Pitch and orientation-to-target correction (v0.4.32–v0.4.33)

**Problem:** An early orientation-to-geographic-target conversion did not
preserve the intended physical pitch in MapLibre.

**Approach:** Reconstruct target altitude consistently from horizontal look
distance, camera altitude, and intended pitch, and verify calculated/actual
MapLibre parity.

**Result:** Intended, calculated, and actual pitch aligned without raising
MapLibre's pitch limit. A 15-degree Wide floor was evaluated only while the
risk controller was active.

**Decision and lesson:** The geometric correction was accepted as a research
finding. Do not clamp MapLibre output to fix physical composition; construct
coherent camera/target geometry instead.

## Composition-aware recovery (v0.4.34–v0.4.35)

**Problem:** Risk-gated recovery could remain oriented far from the runner and
normal route target even when aggregate continuity metrics improved.

**Approach:** Apply bounded orientation-space correction during recovery and a
narrow predictive boundary handoff. Geographic targets continued to be derived
from the final orientation rather than interpolated directly.

**Result:** The `normal_blend` candidate reduced off-route deviation and made
the final handoff small, but individual recovery frames still looked far from
the runner. Predictive boundary correction did not resolve the underlying shot
composition.

**Decision and lesson:** Rejected. Aggregate bearing metrics must be paired with
subject/route composition checks at critical frames.

## Fold overview shot (v0.4.36–v0.4.39)

**Problem:** Orientation controllers were trying to preserve a follow shot
through geometry where a follow shot was intrinsically awkward.

**Approach:** Treat the fold as a cinematic event. Blend camera position,
altitude, and target toward a stable overview anchor spanning the local route,
then return atomically to the normal Wide trajectory. Duration/FPS and frame
budgets were evaluated, including 6/4/6 and 5/4/5 enter/overview/exit variants
at 12 FPS.

**Result:** The overview composition showed the fold clearly and avoided the
near-target reversal. The 6/4/6 budget was retained, with 0.5 s enter, 1/3 s
overview, and 0.5 s exit. Selected geometry used 1.25 altitude and rear-distance
multipliers with 150 m transitions.

**Decision and lesson:** Accepted. When route geometry changes the meaning of a
shot, plan a different shot rather than forcing the original camera to recover.

## Camera-aware frame allocation (v0.4.37–v0.4.39)

**Problem:** Adding a cinematic event without reserving output frames could
distort route endpoints, total duration, or normal-route pacing.

**Approach:** Reserve final output frames for enter/overview/exit phases while
allocating the remaining frames before and after the event using the same
curvature cost. Require exact start/end, monotonic progress, and structural
normal frames.

**Result:** The planner preserved total frame count and duration. Infeasible or
ambiguous allocations could be identified before applying any shot geometry.

**Decision and lesson:** Accepted with atomic fallback. Partial cinematic plans
must never leak into the ordinary trajectory.

## Canonical output-independent detection (v0.4.40)

**Problem:** Event detection based on output frames could change with video FPS,
duration, or timing allocation.

**Approach:** Analyze one dense physical trajectory at fixed 5 m observation
spacing. Require the conjunction of camera-target proximity below 30 m, at
least 90 degrees of physical-view rotation over 20 m, and at least 135 degrees
of route reversal over 50 m, with 75 m detector context.

**Result:** Event boundaries and severity remained invariant across output
durations and frame rates, while ordinary routes did not trigger.

**Decision and lesson:** Accepted as `physical_camera/event_detection.py`.
Detection consumes canonical route geometry and never output timing.

## Canonical detector-to-planner integration (v0.4.41)

**Problem:** The selected detector, timing allocator, and overview shot needed a
single data flow without duplicating dense trajectories or changing ordinary
Wide output.

**Approach:** Share canonical physical data between curvature timing and event
detection, feed detected events into the planner, and validate production/
prototype parity before migration.

**Result:** No-event Wide, Chase, and Legacy paths remained unchanged. One
feasible fold received the complete shot; multiple or infeasible events fell
back atomically with diagnostics.

**Decision and lesson:** Accepted as the production integration architecture.

## Production `fold_overview_v1` (v0.5.0–v0.5.1)

The production profile is explicit opt-in and valid only for physical Wide. Its
detector, timing, and shot constants are immutable and versioned. Rendering
continues through production `setPhysicalCameraFrame()` and
`calculateCameraOptionsFromTo()`; the renderer contains no cinematic policy.

v0.5.1 replaced uploaded-route and untracked-prototype regression dependencies
with four deterministic synthetic fixtures. Production camera behavior did not
change.

## Future comparison tooling

Visual A/B comparison remains valuable, but the former prototype harness grew
to depend on many rejected experiments. If camera development resumes, build a
supported tool at `scripts/gpx_flyover/tools/render_camera_comparison.py` using
only production RoutePath, trajectory, planner, renderer, and job/file APIs.
Keep video generation explicit and outside `test_all.sh`.
