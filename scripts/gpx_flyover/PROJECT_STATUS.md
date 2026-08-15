# GPX Flyover — Current Status

## Version

v0.4 development

## Known working baseline

v0.3.2

## Current status

Camera architecture extracted from task.py.

Implemented:

- BaseCamera
- ChaseCamera
- camera factory
- camera frame generation
- MapLibre standard camera rendering

## Current camera modes

- chase

## In progress

- configurable pitch
- improved cinematic camera behavior
- additional camera modes

## Known limitations

MapLibre FreeCameraOptions is unavailable in the installed version.

The renderer currently uses map.jumpTo().

## Last validated

Camera Python tests pass.

Actual generated video is required for visual validation.

## Next task

Make camera pitch configurable from the camera frame and pass it through
flyover.html to MapLibre.