# GPX Flyover — Current Status

## Version

v0.5.2 prototype cleanup

## Known working baseline

v0.3.2

## Current camera architecture

```text
BaseCamera
 ├─ ChaseCamera
 └─ WideCamera
```

Camera creation is handled by `create_camera(mode, options)`.

## Implemented

- BaseCamera shared geographic and smoothing helpers
- ChaseCamera, preserving the v0.3.2 chase behavior by default
- WideCamera, using wider distance, altitude, and look-ahead defaults
- camera factory and frame generation
- frame-driven pitch from camera options through `task.py` to MapLibre
- MapLibre standard-camera rendering through `map.jumpTo()`
- normal uploaded-file job pipeline and `test_video.sh`
- production physical Chase/Wide pipeline using RoutePath, distance-aware
  smoothing, curvature-aware timing, and `calculateCameraOptionsFromTo()`
- explicitly opt-in physical Wide `fold_overview_v1` cinematic profile
- output-independent canonical severe-fold detection and atomic fallback

## Current camera modes

- chase
- wide

## In progress

- improved cinematic camera behavior
- additional camera modes
- optional future orientation fields such as roll
- enabled project-level `camera.pipeline`: `legacy` (default) or `physical`

## Test infrastructure

- `test_all.sh` performs syntax, import, deterministic camera-frame, and
  browser-camera checks without generating a video.
- `test_camera_frames.py` validates Chase and Wide frame contracts.
- `test_camera.py` validates MapLibre bearing and pitch handoff.
- `test_camera_config.py` validates pipeline, physical timing, policy mapping,
  legacy-option preservation, and cinematic-profile validation.
- `test_cinematic_pipeline.py` validates the production detector, immutable
  profile, planner, fallback, metadata, default identity, timing independence,
  and cinematic geometry using self-contained synthetic routes from
  `test_fixtures/`; it does not depend on worker upload storage.
- `test_video.sh` is the explicit end-to-end rendering tool; it is not run by
  `test_all.sh`.
- Historical physical-camera and cinematic experiments are summarized in
  `docs/camera_research_history.md`. Mandatory tests use supported production
  modules rather than executable prototype sources.

## Known limitations

MapLibre FreeCameraOptions is unavailable in the installed version.

The renderer currently uses map.jumpTo().

MapLibre receives center, zoom, bearing, and pitch. The camera's calculated
latitude/longitude is reduced to altitude-derived zoom rather than being a
direct MapLibre free-camera position.

The physical pipeline uses `calculateCameraOptionsFromTo()` with RoutePath,
distance-aware smoothing, and shared curvature weight 5. Chase and Wide have
been visually validated through the normal production job path.

`flyover.html` exposes a tested physical-camera entry point using
`calculateCameraOptionsFromTo()`. task.py now selects it for the physical
pipeline after RoutePath timing and PhysicalCameraTrajectory frame generation.
FreeCameraOptions is neither needed nor used.

`camera.pipeline` defaults to `legacy`. Physical configuration validates
`timing_mode` (`curvature` by default, or `uniform`) and a finite non-negative
`curvature_weight` (default 5), then resolves mode to central Chase/Wide policy
constants. Physical geometry is not job-configurable. Legacy geometry remains
configurable through its established options; Wide's legacy pitch default is
55 degrees.

Physical timing supports `uniform` and `curvature` (the default) with a default
curvature weight of 5. Physical failures are explicit and never fall back to
legacy. Legacy remains supported and unchanged; videos are still generated only
on explicit user request.

`fold_overview_v1` is available only for physical Wide and must be requested
explicitly. Its detector and shot constants are frozen in an immutable,
versioned profile. If a complete cinematic allocation is infeasible, it returns
ordinary physical Wide atomically with a machine-readable reason. Multi-event
cinematography is not implemented; ambiguous multiple-event routes fall back.

Roll is not implemented.

## Last validated

Camera-frame and browser tests are available. Rendering changes require an
explicit test video and visual comparison against the v0.3.2 baseline.

## Next task

Maintain the released `fold_overview_v1` profile and production regression
coverage while retaining legacy and ordinary physical modes as rollback paths.
