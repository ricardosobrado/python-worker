# GPX Flyover Project — Codex Context

## Project

GPX Flyover is an AI-powered video generation pipeline that converts a GPX activity
into a cinematic 3D flyover/chase video.

The project runs inside the `python-worker` Docker container on a Raspberry Pi 5.

## Environment

Host:
- Raspberry Pi 5
- Linux ARM64
- Docker
- Portainer

Docker container:
- Name: python-worker

Important container paths:

/scripts
    -> /srv/dev-disk-by-uuid-8a9d9319-aa5a-4ce0-ab7f-ca104accb788/docker_volumes/python-worker/scripts

/app/app
    -> /srv/dev-disk-by-uuid-8a9d9319-aa5a-4ce0-ab7f-ca104accb788/docker_volumes/python-worker/app

/data
    -> /srv/dev-disk-by-uuid-8a9d9319-aa5a-4ce0-ab7f-ca104accb788/docker_volumes/python-worker/data

The Docker data root is now on the SSD:

/srv/dev-disk-by-uuid-8a9d9319-aa5a-4ce0-ab7f-ca104accb788/docker

## Project location

Inside the container:

/scripts/gpx_flyover

On the Raspberry Pi:

/srv/dev-disk-by-uuid-8a9d9319-aa5a-4ce0-ab7f-ca104accb788/docker_volumes/python-worker/scripts/gpx_flyover

## Current architecture

The project currently contains:

- task.py
- flyover.html
- test_camera.py
- test_camera_frames.py
- test_all.sh
- test_video.sh
- cameras/base.py
- cameras/chase.py
- cameras/wide.py
- cameras/__init__.py

Camera architecture:

BaseCamera
    |
    +-- ChaseCamera
    +-- WideCamera
    +-- future camera implementations

Camera creation is handled by:

cameras/__init__.py

using:

create_camera(mode, options)

## Camera system

BaseCamera defines the camera interface.

ChaseCamera implements a cinematic camera following behind the route.

WideCamera implements a wider cinematic view using larger distance, altitude,
and look-ahead defaults.

Current chase camera parameters include:

- height
- distance
- look_ahead
- position_smoothing
- bearing_smoothing
- height_smoothing

Camera frames contain:

- runner position
- camera position
- target/look-at position
- bearing
- pitch

## MapLibre

The browser renderer uses MapLibre.

IMPORTANT:

FreeCameraOptions is NOT available in the current MapLibre version used by this
project.

Previous testing showed:

map.getFreeCameraOptions === undefined
map.setFreeCameraOptions === undefined
map.freeCameraOptions === undefined

Therefore DO NOT introduce FreeCameraOptions unless the MapLibre version is
explicitly upgraded and tested.

The `physical_camera/` core is connected to `task.py` as the explicit physical
pipeline. It uses `calculateCameraOptionsFromTo()`, not FreeCameraOptions.
The `camera.pipeline` option is validated as `legacy` or `physical`; legacy is
the default production path. Physical production execution uses RoutePath,
uniform or curvature-aware timing, PhysicalCameraTrajectory, and
`setPhysicalCameraFrame()`. Physical policies remain centrally defined and use
shared default curvature timing weight 5. Historical camera research is
summarized in `docs/camera_research_history.md`; no mandatory test depends on
prototype code.
Production `flyover.html` exposes `setPhysicalCameraFrame(frame)` using
`calculateCameraOptionsFromTo()`; task.py selects it for physical jobs. Its
Chase and Wide browser fixtures pass without pitch clamping.

The current renderer uses the standard MapLibre camera API:

map.jumpTo()

The current camera renderer uses:

- center
- zoom
- bearing
- pitch

## Current renderer

flyover.html contains:

window.setCameraFrame(...)

The current implementation converts camera altitude into a MapLibre zoom value
and applies the frame-provided bearing and pitch.

Pitch is configurable through legacy camera options. Chase defaults to 58
degrees; Wide defaults to 55 degrees.

## Camera pipeline configuration

`camera.pipeline` defaults to `legacy`. Legacy accepts the existing camera
geometry, smoothing, pitch, and Wide composition options unchanged.

`camera.pipeline: "physical"` validates `mode: "chase" | "wide"`, maps the
mode to the centrally defined `CHASE_POLICY` or `WIDE_POLICY`, and accepts only
`timing_mode: "uniform" | "curvature"` and a finite non-negative
`curvature_weight` (default `5.0`). Physical geometry is not job-configurable.
Physical execution is enabled. It never falls back silently to legacy if its
trajectory or renderer validation fails. Explicit video generation remains
user-requested through the normal job flow or `test_video.sh`; that script
continues to use legacy by default.

Physical Wide also supports the explicitly opt-in, versioned
`camera.cinematic_events: "fold_overview_v1"` profile. Omission or `"off"`
preserves ordinary physical Wide exactly. The profile uses output-independent
canonical severe-fold detection, atomic feasibility/fallback, and the frozen
fold-overview shot. It is invalid with legacy or Chase. The browser renderer
remains unaware of cinematic policy and receives only final physical geometry.
Its permanent regression coverage uses deterministic synthetic routes under
`test_fixtures/`; normal automated tests do not require uploaded GPX files.

## Important project history

Versions:

v0.3
v0.3.2
v0.4 development
v0.5 physical cinematic production

v0.3.2 was a working baseline.

The camera system was extracted from task.py into:

cameras/base.py
cameras/chase.py
cameras/__init__.py

The extraction should preserve the visual behavior of v0.3.2 unless explicitly
changing the camera behavior.

There is also:

task_v04_working.py
task_v032_backup.py

These are historical/reference versions.

DO NOT modify backup/reference files unless explicitly requested.

## Testing

Python files can be tested from inside the container.

Example:

docker exec python-worker python -m py_compile \
    /scripts/gpx_flyover/cameras/base.py \
    /scripts/gpx_flyover/cameras/chase.py

For camera imports:

docker exec python-worker sh -c '
cd /scripts/gpx_flyover &&
python -c "
from cameras import create_camera
"
'

## Important constraints

1. Preserve the existing working v0.3.2 behavior unless a change is explicitly
   requested.

2. Make incremental changes.

3. Test after each meaningful change.

4. Do not rewrite task.py unnecessarily.

5. Do not introduce MapLibre FreeCameraOptions.

6. Do not modify Docker configuration unless explicitly requested.

7. Do not modify historical backup files.

8. Before changing camera behavior, understand the existing ChaseCamera implementation.

9. Prefer small, reversible changes.

10. When something fails, inspect the actual error before proposing a workaround.

## Current goal

Maintain the released physical camera and `fold_overview_v1` behavior while
keeping Legacy and ordinary physical modes as rollback paths. Frame-driven
pitch is implemented; roll is not.

## Workflow

Before making changes:

1. Inspect the relevant files.
2. Explain the proposed change.
3. Make the smallest reasonable change.
4. Run the relevant tests.
5. If rendering changes, generate a test video.
6. Compare behavior against the v0.3.2 baseline.

Do not assume a change is visually correct merely because the Python tests pass.
For camera changes, the generated video is the final validation.


# Testing Protocol

Every implementation change must follow this process.

## Phase 1 — Static validation

After modifying Python files:

1. Run Python compilation:

docker exec python-worker python -m py_compile \
    /scripts/gpx_flyover/cameras/base.py \
    /scripts/gpx_flyover/cameras/chase.py \
    /scripts/gpx_flyover/cameras/__init__.py \
    /scripts/gpx_flyover/task.py

2. Run the project unit/integration tests.

3. If any test fails, stop and fix the problem before continuing.

## Phase 2 — Camera API validation

When camera code changes:

Run the camera test suite inside the container.

Verify:

- camera can be created
- camera accepts the requested options
- camera produces the expected number of frames
- every frame contains the required fields
- latitude/longitude values are valid
- camera position is valid
- bearing is valid
- pitch is valid when supported

Do not proceed if camera API validation fails.

## Phase 3 — Job/API validation

When task.py, job_manager.py, database.py, or API behavior changes:

Test the complete job pipeline:

1. Submit a test job.
2. Verify HTTP response.
3. Verify job is queued.
4. Verify job starts.
5. Verify job completes.
6. Verify result file exists.
7. Verify job status is completed.

If the job fails, inspect the job error and traceback before making another change.

## Phase 4 — Video validation

When rendering behavior changes:

Generate a short test video.

Use:

- duration: 5 seconds
- FPS: 12
- resolution: 1280x720

After rendering, inspect the video using ffprobe.

Verify:

- codec = h264
- width = 1280
- height = 720
- FPS = 12
- duration ≈ 5 seconds
- output file exists
- output file size > 0

Example:

ffprobe -v error \
-show_entries stream=codec_name,width,height,r_frame_rate,avg_frame_rate \
-show_entries format=duration,size \
-of default=noprint_wrappers=1 \
OUTPUT_FILE

## Phase 5 — Visual validation

For camera changes, technical tests are not sufficient.

A test video must be generated.

Compare the new result with the known v0.3.2 baseline.

Check:

- runner remains visible
- camera follows the route
- camera stays behind the runner
- camera does not jump unexpectedly
- bearing changes smoothly
- altitude changes smoothly
- pitch behaves correctly
- route remains visible
- no rendering glitches
- video duration is correct

If the visual result is worse than the baseline, do not consider the change complete.

## Phase 6 — Regression validation

Before declaring a task complete:

Run all relevant automated tests again.

Do not modify the v0.3.2 backup files.

## Test philosophy

Prefer small changes.

After each meaningful change:

CODE CHANGE
    ↓
PYTHON TEST
    ↓
CAMERA TEST
    ↓
RENDER 5s TEST VIDEO
    ↓
FFPROBE VALIDATION
    ↓
VISUAL CHECK
    ↓
PASS / FAIL

Never make many unrelated changes before testing.


## Development Approval Policy

Codex must use a two-step implementation process.

Before modifying files:
1. Inspect the relevant implementation.
2. Propose a plan.
3. Identify affected files and regression risks.
4. Wait for explicit user approval.

After approval:
1. Implement only the approved change.
2. Run the relevant automated tests.
3. Run test_all.sh.
4. Do not generate a video unless explicitly requested.
5. Do not commit changes.
6. Report the changes and test results.

Git commits are controlled by the user.
