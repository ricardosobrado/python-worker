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

echo "[1/4] Python syntax validation..."

docker exec "$CONTAINER" python -m py_compile \
    "$PROJECT_DIR/task.py" \
    "$PROJECT_DIR/cameras/base.py" \
    "$PROJECT_DIR/cameras/chase.py" \
    "$PROJECT_DIR/cameras/__init__.py"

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

echo "[2/4] Camera import test..."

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
# 3. Camera tests
# --------------------------------------------------

echo "[3/4] Camera tests..."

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
# 4. Task module import
# --------------------------------------------------

echo "[4/4] Task module import..."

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