#!/usr/bin/env bash

set -u

CONTAINER="python-worker"
PROJECT_DIR="/scripts/gpx_flyover"

FAILED=0

echo
echo "========================================"
echo " GPX FLYOVER TEST SUITE"
echo "========================================"
echo

# --------------------------------------------------
# 1. Python syntax
# --------------------------------------------------

echo "[1/10] Python syntax validation..."

docker exec "$CONTAINER" python -m py_compile \
    "$PROJECT_DIR/task.py" \
    "$PROJECT_DIR/cameras/base.py" \
    "$PROJECT_DIR/cameras/chase.py" \
    "$PROJECT_DIR/cameras/wide.py" \
    "$PROJECT_DIR/cameras/__init__.py" \
    "$PROJECT_DIR/camera_config.py" \
    "$PROJECT_DIR/test_camera_config.py" \
    "$PROJECT_DIR/test_task_pipeline.py" \
    "$PROJECT_DIR/test_cinematic_pipeline.py" \
    "$PROJECT_DIR/test_fixtures/__init__.py" \
    "$PROJECT_DIR/test_fixtures/cinematic_routes.py" \
    "$PROJECT_DIR/physical_camera/canonical_data.py" \
    "$PROJECT_DIR/physical_camera/cinematic_events.py" \
    "$PROJECT_DIR/physical_camera/event_detection.py" \
    "$PROJECT_DIR/physical_camera/frame_planner.py" \
    "$PROJECT_DIR/physical_camera/shots/fold_overview.py" \
    "$PROJECT_DIR/prototypes/test_physical_camera.py"

if [ $? -eq 0 ]; then
    echo "      PASS"
else
    echo "      FAIL"
    FAILED=1
fi

echo

# --------------------------------------------------
# 2. Camera import
# --------------------------------------------------

echo "[2/10] Camera import test..."

docker exec "$CONTAINER" sh -c "
    cd '$PROJECT_DIR' &&
    python -c '
from cameras import create_camera
print(\"Camera import OK\")
'
"

if [ $? -eq 0 ]; then
    echo "      PASS"
else
    echo "      FAIL"
    FAILED=1
fi

echo

# --------------------------------------------------
# 3. Deterministic camera-frame contract tests
# --------------------------------------------------

echo "[3/10] Camera frame contract tests..."

docker exec "$CONTAINER" sh -c "
    cd '$PROJECT_DIR' &&
    python test_camera_frames.py
"

if [ $? -eq 0 ]; then
    echo "      PASS"
else
    echo "      FAIL"
    FAILED=1
fi

echo

# --------------------------------------------------
# 4. Browser camera test
# --------------------------------------------------

echo "[4/10] Browser camera test..."

docker exec "$CONTAINER" sh -c "
    cd '$PROJECT_DIR' &&
    python test_camera.py
"

if [ $? -eq 0 ]; then
    echo "      PASS"
else
    echo "      FAIL"
    FAILED=1
fi

echo

# --------------------------------------------------
# 5. Physical camera prototype diagnostic
# --------------------------------------------------

echo "[5/10] Physical camera prototype diagnostic..."

docker exec "$CONTAINER" sh -c "
    cd '$PROJECT_DIR' &&
    python prototypes/test_physical_camera.py
"

if [ $? -eq 0 ]; then
    echo "      PASS"
else
    echo "      FAIL"
    FAILED=1
fi

echo

# --------------------------------------------------
# 6. Extracted physical-camera core
# --------------------------------------------------

echo "[6/10] Extracted physical-camera core..."

docker exec "$CONTAINER" sh -c "cd '$PROJECT_DIR' && python test_physical_camera_core.py"

if [ $? -eq 0 ]; then echo "      PASS"; else echo "      FAIL"; FAILED=1; fi

echo

echo "[7/10] Physical renderer browser contract..."
docker exec "$CONTAINER" sh -c "cd '$PROJECT_DIR' && python test_physical_renderer.py"
if [ $? -eq 0 ]; then echo "      PASS"; else echo "      FAIL"; FAILED=1; fi
echo

# --------------------------------------------------
# 7. Task module import
# --------------------------------------------------

echo "[8/10] Task module import..."

docker exec "$CONTAINER" sh -c "
    cd '$PROJECT_DIR' &&
    python -c '
import task
print(\"task.py import OK\")
'
"

if [ $? -eq 0 ]; then
    echo "      PASS"
else
    echo "      FAIL"
    FAILED=1
fi

echo

echo "[9/10] Camera configuration tests..."
docker exec "$CONTAINER" sh -c "cd '$PROJECT_DIR' && python test_camera_config.py"
if [ $? -eq 0 ]; then
    echo "      PASS"
else
    echo "      FAIL"
    FAILED=1
fi

echo

echo "[10/10] Task camera pipeline tests..."
docker exec "$CONTAINER" sh -c "cd '$PROJECT_DIR' && python test_task_pipeline.py && python test_cinematic_pipeline.py"
if [ $? -eq 0 ]; then
    echo "      PASS"
else
    echo "      FAIL"
    FAILED=1
fi

echo
echo "========================================"

if [ "$FAILED" -eq 0 ]; then
    echo " RESULT: PASS"
    echo "========================================"
    exit 0
else
    echo " RESULT: FAIL"
    echo "========================================"
    exit 1
fi
