# GPX Flyover — Current Status

## Version

v0.4 development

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

## Current camera modes

- chase
- wide

## In progress

- improved cinematic camera behavior
- additional camera modes
- optional future orientation fields such as roll
- extracted, validated `physical_camera/` core; it is not yet wired into
  `task.py`, so legacy rendering remains the production default
- enabled project-level `camera.pipeline`: `legacy` (default) or `physical`

## Test infrastructure

- `test_all.sh` performs syntax, import, deterministic camera-frame, and
  browser-camera checks without generating a video.
- `test_camera_frames.py` validates Chase and Wide frame contracts.
- `test_camera.py` validates MapLibre bearing and pitch handoff.
- `test_camera_config.py` validates pipeline, physical timing, policy mapping,
  legacy-option preservation, and the physical execution guard.
- `test_video.sh` is the explicit end-to-end rendering tool; it is not run by
  `test_all.sh`.

## Known limitations

MapLibre FreeCameraOptions is unavailable in the installed version.

The renderer currently uses map.jumpTo().

MapLibre receives center, zoom, bearing, and pitch. The camera's calculated
latitude/longitude is reduced to altitude-derived zoom rather than being a
direct MapLibre free-camera position.

The physical prototype instead uses `calculateCameraOptionsFromTo()` with
RoutePath, distance-aware smoothing, and shared curvature weight 5. It has
been visually validated for Chase and Wide, but remains inactive in production.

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

Roll is not implemented.

## Last validated

Camera-frame and browser tests are available. Rendering changes require an
explicit test video and visual comparison against the v0.3.2 baseline.

## Next task

Continue cinematic-camera development while preserving the v0.3.2 baseline.
