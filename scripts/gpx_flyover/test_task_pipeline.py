"""Fast deterministic coverage for task-level camera pipeline selection."""

import math
import os

os.environ.setdefault("MAPTILER_KEY", "test-key")

from cameras import create_camera
from cameras.base import BaseCamera
from camera_config import normalize_camera_config
from physical_camera import CHASE_POLICY, WIDE_POLICY, RoutePath
from task import (
    build_physical_camera_frames,
    get_options,
    resample_points,
    run,
)


def route_fixture(include_duplicate=False):
    latitude, longitude = 52.0, 21.0
    points = [(latitude, longitude, 100.0)]

    for index in range(301):
        bearing = 0.0 if index < 150 else 90.0
        latitude, longitude = BaseCamera.offset_point(
            latitude,
            longitude,
            bearing,
            1.0,
        )
        points.append((latitude, longitude, 100.0 + index * 0.05))

    if include_duplicate:
        points.insert(80, points[80])

    return points


def assert_physical_sequence(raw_points, timing_mode):
    config = normalize_camera_config({
        "pipeline": "physical",
        "mode": "chase",
        "timing_mode": timing_mode,
    })
    distances, frames = build_physical_camera_frames(
        raw_points,
        12,
        config,
    )
    route = RoutePath(raw_points)

    assert len(distances) == 12
    assert len(frames) == 12
    assert distances[0] == 0.0
    assert math.isclose(distances[-1], route.total_distance_m, abs_tol=1e-9)
    assert all(second >= first for first, second in zip(distances, distances[1:]))

    for distance, frame in zip(distances, frames):
        runner = route.point_at_distance(distance)
        assert math.isclose(frame["runner_lat"], runner.latitude, abs_tol=1e-9)
        assert math.isclose(frame["runner_lon"], runner.longitude, abs_tol=1e-9)
        assert all(math.isfinite(value) for value in frame.values())


def main():
    raw_points = route_fixture()
    legacy_options = {
        "mode": "chase",
        "height": 110,
        "distance": 175,
        "look_ahead": 110,
        "pitch": 58,
    }

    omitted = get_options({"camera": legacy_options})
    explicit = get_options({
        "camera": {"pipeline": "legacy", **legacy_options},
    })
    assert omitted["camera_pipeline"] == "legacy"
    assert explicit["camera_pipeline"] == "legacy"
    assert omitted["camera"] == legacy_options
    assert explicit["camera"] == legacy_options
    assert len(create_camera(omitted["camera_mode"], omitted["camera"]).build_path(resample_points(raw_points, 12))) == 12

    chase = normalize_camera_config({"pipeline": "physical", "mode": "chase"})
    wide = normalize_camera_config({"pipeline": "physical", "mode": "wide"})
    assert chase.physical_policy is CHASE_POLICY
    assert wide.physical_policy is WIDE_POLICY
    assert wide.cinematic_events == "off"
    cinematic = get_options({
        "camera": {
            "pipeline": "physical",
            "mode": "wide",
            "timing_mode": "curvature",
            "curvature_weight": 5,
            "cinematic_events": "fold_overview_v1",
        },
    })
    assert cinematic["physical_camera_config"].cinematic_events == "fold_overview_v1"
    assert_physical_sequence(raw_points, "uniform")
    assert_physical_sequence(raw_points, "curvature")
    assert_physical_sequence(route_fixture(include_duplicate=True), "curvature")

    try:
        normalize_camera_config({"pipeline": "physical", "height": 230})
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid physical configuration was accepted")

    try:
        run({
            "input": {"path": "/not-present.gpx"},
            "options": {"camera": {"pipeline": "physical"}},
            "output_dir": "/not-used",
        })
    except FileNotFoundError:
        pass
    else:
        raise AssertionError("Physical job did not pass the execution guard location")

    print("Task camera pipeline tests passed.")


if __name__ == "__main__":
    main()
