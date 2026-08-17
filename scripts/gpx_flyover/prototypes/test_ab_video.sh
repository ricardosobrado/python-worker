#!/usr/bin/env bash

set -euo pipefail

CONTAINER="python-worker"
PROJECT_ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
UPLOADS_DIR="$PROJECT_ROOT/data/uploads"

FILE_ID="${1:-}"
MODE="${2:-chase}"
TRAJECTORY="${3:-legacy}"
CURVATURE_WEIGHT="${4:-}"

if [[ -z "$FILE_ID" ]]; then
    echo "Usage: $0 <file_id> [chase|wide] [legacy|unified|unified_timing_compare|unified_curvature] [curvature_weight]" >&2
    exit 2
fi

if [[ "$FILE_ID" == */* || "$FILE_ID" == .* ]]; then
    echo "Invalid file_id: $FILE_ID" >&2
    exit 2
fi

case "$MODE" in
    chase|wide)
        ;;
    *)
        echo "Camera mode must be chase or wide; received: $MODE" >&2
        exit 2
        ;;
esac

case "$TRAJECTORY" in
    legacy|unified|unified_timing_compare|unified_curvature)
        ;;
    *)
        echo "Trajectory must be legacy, unified, unified_timing_compare, or unified_curvature; received: $TRAJECTORY" >&2
        exit 2
        ;;
esac

if [[ "$TRAJECTORY" == "unified_curvature" ]]; then
    if [[ ! "$CURVATURE_WEIGHT" =~ ^[0-9]+(\.[0-9]+)?$ ]]; then
        echo "unified_curvature requires a non-negative numeric curvature weight." >&2
        exit 2
    fi
elif [[ -n "$CURVATURE_WEIGHT" ]]; then
    echo "A curvature weight is valid only with unified_curvature." >&2
    exit 2
fi

if [[ ! -d "$UPLOADS_DIR/$FILE_ID" ]]; then
    echo "No upload directory found for file_id: $FILE_ID" >&2
    exit 1
fi

mapfile -t GPX_FILES < <(
    find "$UPLOADS_DIR/$FILE_ID" \
        -maxdepth 1 \
        -type f \
        -iname '*.gpx' \
        -printf '%f\n' |
    sort
)

if [[ "${#GPX_FILES[@]}" -ne 1 ]]; then
    echo "Expected exactly one GPX file for file_id $FILE_ID; found ${#GPX_FILES[@]}." >&2
    exit 1
fi

GPX_FILENAME="${GPX_FILES[0]}"
GPX_STEM="${GPX_FILENAME%.*}"
TIMESTAMP="$(date -u +%Y%m%dT%H%M%SZ)"
RUN_NAME="${GPX_STEM}_${MODE}_${TIMESTAMP}"
CONTAINER_OUTPUT_DIR="/tmp/gpx_flyover_ab_${FILE_ID}_${TIMESTAMP}"
CONTAINER_GPX="/data/uploads/${FILE_ID}/${GPX_FILENAME}"
CONTAINER_SUMMARY="${CONTAINER_OUTPUT_DIR}/summary.json"

if [[ "$TRAJECTORY" == "unified_timing_compare" ]]; then
    OUTPUT_SUFFIXES=("uniform_physical" "curvature_physical")
elif [[ "$TRAJECTORY" == "unified_curvature" ]]; then
    printf -v WEIGHT_LABEL '%g' "$CURVATURE_WEIGHT"
    WEIGHT_LABEL="${WEIGHT_LABEL//./_}"
    OUTPUT_SUFFIXES=("curvature_w${WEIGHT_LABEL}")
else
    PHYSICAL_SUFFIX="physical_camera"
    if [[ "$TRAJECTORY" == "unified" ]]; then
        PHYSICAL_SUFFIX="unified_physical"
    fi
    OUTPUT_SUFFIXES=("baseline" "$PHYSICAL_SUFFIX")
fi

CONTAINER_OUTPUTS=()
HOST_OUTPUTS=()
for suffix in "${OUTPUT_SUFFIXES[@]}"; do
    CONTAINER_OUTPUTS+=("${CONTAINER_OUTPUT_DIR}/${RUN_NAME}_${suffix}.mp4")
    HOST_OUTPUTS+=("/tmp/${RUN_NAME}_${suffix}.mp4")
done

for host_output in "${HOST_OUTPUTS[@]}"; do
    if [[ -e "$host_output" ]]; then
        echo "Refusing to overwrite an existing A/B output in /tmp: $host_output" >&2
        exit 1
    fi
done

echo "GPX: $GPX_FILENAME"
echo "file_id: $FILE_ID"
echo "Mode: $MODE"
echo "Trajectory: $TRAJECTORY"
if [[ "$TRAJECTORY" == "unified_curvature" ]]; then
    echo "Curvature weight: $CURVATURE_WEIGHT m per degree"
fi
echo "Duration: 5s | FPS: 12 | Resolution: 1280x720"

RENDER_ARGUMENTS=(
    --gpx-path "$CONTAINER_GPX"
    --mode "$MODE"
    --trajectory "$TRAJECTORY"
    --output-dir "$CONTAINER_OUTPUT_DIR"
    --timestamp "$TIMESTAMP"
)

if [[ "$TRAJECTORY" == "unified_curvature" ]]; then
    RENDER_ARGUMENTS+=(--curvature-weight "$CURVATURE_WEIGHT")
fi

docker exec "$CONTAINER" python \
    /scripts/gpx_flyover/prototypes/render_ab_comparison.py \
    "${RENDER_ARGUMENTS[@]}"

for container_output in "${CONTAINER_OUTPUTS[@]}" "$CONTAINER_SUMMARY"; do
    if ! docker exec "$CONTAINER" test -s "$container_output"; then
        echo "Expected output is missing or empty: $container_output" >&2
        exit 1
    fi
done

for index in "${!CONTAINER_OUTPUTS[@]}"; do
    docker cp "$CONTAINER:${CONTAINER_OUTPUTS[$index]}" "${HOST_OUTPUTS[$index]}"
done

for host_output in "${HOST_OUTPUTS[@]}"; do
    if [[ ! -s "$host_output" ]]; then
        echo "Host output is missing or empty: $host_output" >&2
        exit 1
    fi
done

echo
echo "MP4 metadata:"

for host_output in "${HOST_OUTPUTS[@]}"; do
    echo "$(basename "$host_output")"

    docker exec "$CONTAINER" ffprobe \
        -v error \
        -select_streams v:0 \
        -show_entries stream=codec_name,width,height,avg_frame_rate \
        -show_entries format=duration,size \
        -of json \
        "$CONTAINER_OUTPUT_DIR/$(basename "$host_output")"

    echo "host_file_size_bytes: $(stat -c%s "$host_output")"
done

echo
echo "Physical-camera diagnostics:"

docker exec "$CONTAINER" python -c '
import json
import sys

summary = json.load(open(sys.argv[1], encoding="utf-8"))
diagnostics = summary["physical_diagnostics"]
if summary["input"]["trajectory"] == "unified_timing_compare":
    for strategy, values in diagnostics.items():
        print(f"{strategy}:")
        for key, value in values.items():
            print(f"  {key}: {value}")
else:
    for key, value in diagnostics.items():
        print(f"{key}: {value}")
' "$CONTAINER_SUMMARY"

echo
for host_output in "${HOST_OUTPUTS[@]}"; do
    echo "Copied to: $host_output"
done
