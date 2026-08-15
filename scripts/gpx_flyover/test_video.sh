#!/usr/bin/env bash

set -euo pipefail

CONTAINER="python-worker"
API_BASE="http://127.0.0.1:8000/api/v1"
PROJECT_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
UPLOADS_DIR="$PROJECT_ROOT/data/uploads"

DEFAULT_DURATION=15
FPS=12
POLL_SECONDS=2

FILE_ID="${1:-}"
DURATION="${2:-$DEFAULT_DURATION}"

if ! [[ "$DURATION" =~ ^[0-9]+([.][0-9]+)?$ ]] ||
   ! awk "BEGIN { exit !($DURATION > 0) }"; then
    echo "Duration must be a positive number of seconds." >&2
    exit 2
fi

if [[ -z "$FILE_ID" ]]; then
    SOURCE_GPX="$(
        find "$UPLOADS_DIR" \
            -mindepth 2 \
            -maxdepth 2 \
            -type f \
            -iname '*.gpx' \
            -printf '%T@ %p\n' |
        sort -nr |
        head -n 1 |
        cut -d' ' -f2-
    )"

    if [[ -z "$SOURCE_GPX" ]]; then
        echo "No uploaded GPX files found in $UPLOADS_DIR." >&2
        exit 1
    fi

    FILE_ID="$(basename "$(dirname "$SOURCE_GPX")")"
else
    SOURCE_GPX="$(
        find "$UPLOADS_DIR/$FILE_ID" \
            -maxdepth 1 \
            -type f \
            -iname '*.gpx' \
            -print \
            -quit
    )"

    if [[ -z "$SOURCE_GPX" ]]; then
        echo "No uploaded GPX file found for file_id: $FILE_ID" >&2
        exit 1
    fi
fi

GPX_FILENAME="$(basename "$SOURCE_GPX")"
OUTPUT_FILENAME="${GPX_FILENAME%.*}_flyover.mp4"
HOST_OUTPUT="/tmp/$OUTPUT_FILENAME"
CONTAINER_OUTPUT="/tmp/gpx_flyover_${FILE_ID}.mp4"

get_json() {
    docker exec "$CONTAINER" python -c '
import sys
from urllib.request import urlopen

print(urlopen(sys.argv[1]).read().decode())
' "$1"
}

post_json() {
    docker exec -i "$CONTAINER" python -c '
import sys
from urllib.request import Request, urlopen

request = Request(
    sys.argv[1],
    data=sys.stdin.buffer.read(),
    headers={"Content-Type": "application/json"},
    method="POST",
)

print(urlopen(request).read().decode())
' "$1"
}

PAYLOAD="$(
    jq -n \
        --arg file_id "$FILE_ID" \
        --argjson duration "$DURATION" \
        --argjson fps "$FPS" \
        '{
            project: "gpx_flyover",
            input: {file_id: $file_id},
            options: {
                video: {duration: $duration, fps: $fps},
                camera: {mode: "chase"}
            }
        }'
)"

echo "Submitting: $GPX_FILENAME"
echo "file_id: $FILE_ID"
echo "Duration: ${DURATION}s | FPS: $FPS"

JOB_RESPONSE="$(printf '%s' "$PAYLOAD" | post_json "$API_BASE/jobs")"
JOB_ID="$(printf '%s' "$JOB_RESPONSE" | jq -r '.job_id')"

if [[ -z "$JOB_ID" || "$JOB_ID" == "null" ]]; then
    echo "Job submission did not return a job ID:" >&2
    printf '%s\n' "$JOB_RESPONSE" >&2
    exit 1
fi

echo "Job: $JOB_ID"

while true; do
    JOB="$(get_json "$API_BASE/jobs/$JOB_ID")"
    STATUS="$(printf '%s' "$JOB" | jq -r '.status')"

    case "$STATUS" in
        completed)
            break
            ;;
        failed)
            echo "Render failed:" >&2
            printf '%s\n' "$JOB" | jq '.error' >&2
            exit 1
            ;;
        queued|running)
            echo "Status: $STATUS"
            sleep "$POLL_SECONDS"
            ;;
        *)
            echo "Unexpected job status: $STATUS" >&2
            exit 1
            ;;
    esac
done

docker exec "$CONTAINER" python -c '
import sys
from urllib.request import urlopen

with urlopen(sys.argv[1]) as response:
    with open(sys.argv[2], "wb") as output:
        output.write(response.read())
' "$API_BASE/jobs/$JOB_ID/result" "$CONTAINER_OUTPUT"

docker cp "$CONTAINER:$CONTAINER_OUTPUT" "$HOST_OUTPUT"

echo "Video copied to: $HOST_OUTPUT"
