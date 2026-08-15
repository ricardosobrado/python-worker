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

## Test infrastructure

- `test_all.sh` performs syntax, import, deterministic camera-frame, and
  browser-camera checks without generating a video.
- `test_camera_frames.py` validates Chase and Wide frame contracts.
- `test_camera.py` validates MapLibre bearing and pitch handoff.
- `test_video.sh` is the explicit end-to-end rendering tool; it is not run by
  `test_all.sh`.

## Known limitations

MapLibre FreeCameraOptions is unavailable in the installed version.

The renderer currently uses map.jumpTo().

MapLibre receives center, zoom, bearing, and pitch. The camera's calculated
latitude/longitude is reduced to altitude-derived zoom rather than being a
direct MapLibre free-camera position.

Roll is not implemented.

## Last validated

Camera-frame and browser tests are available. Rendering changes require an
explicit test video and visual comparison against the v0.3.2 baseline.

## Next task

Continue cinematic-camera development while preserving the v0.3.2 baseline.
