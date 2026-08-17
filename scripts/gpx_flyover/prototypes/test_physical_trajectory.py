#!/usr/bin/env python3
"""Pure-Python spacing-invariance test for unified physical trajectories."""

from __future__ import annotations

import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path


PROJECT_DIR = Path(__file__).resolve().parents[1]

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from cameras.base import BaseCamera
from prototypes.physical_trajectory import (
    CHASE_POLICY,
    WIDE_POLICY,
    PhysicalCameraPolicy,
    PhysicalCameraTrajectory,
)
from prototypes.route_path import RoutePath, RoutePoint


SPACINGS_M = (10, 25, 50, 100)
CHECKPOINTS_M = (400, 800, 1100, 1400, 1800)
TOTAL_ROUTE_DISTANCE_M = 2000

TOLERANCES = {
    "camera_position_m": 15.0,
    "target_position_m": 2.0,
    "center_position_m": 2.0,
    "bearing_degrees": 3.0,
    "camera_altitude_m": 5.0,
    "physical_pitch_degrees": 1.5,
}


@dataclass(frozen=True)
class SourcePoint:
    distance_m: float
    latitude: float
    longitude: float
    elevation: float


def heading_at(distance_m: float) -> float:
    """Straight, a gentle bend, then an abrupt 90-degree route turn."""

    if distance_m < 600:
        return 0.0

    if distance_m < 1000:
        return (distance_m - 600.0) * 20.0 / 400.0

    if distance_m < 1200:
        return 20.0

    return 110.0


def build_dense_source_path() -> RoutePath:
    latitude = 41.1
    longitude = -8.6
    points = [(latitude, longitude, 100.0)]

    for distance_m in range(1, TOTAL_ROUTE_DISTANCE_M + 1):
        latitude, longitude = BaseCamera.offset_point(
            latitude,
            longitude,
            heading_at(distance_m - 0.5),
            1.0,
        )
        elevation = (
            100.0
            + 0.012 * distance_m
            + 4.0 * math.sin(distance_m / 180.0)
        )
        points.append((latitude, longitude, elevation))

    return RoutePath(points)


SOURCE_PATH = build_dense_source_path()


def build_sampled_path(spacing_m: int) -> RoutePath:
    distances = list(range(0, TOTAL_ROUTE_DISTANCE_M, spacing_m))

    if distances[-1] != TOTAL_ROUTE_DISTANCE_M:
        distances.append(TOTAL_ROUTE_DISTANCE_M)

    return RoutePath(
        (
            point.latitude,
            point.longitude,
            point.elevation,
        )
        for point in (
            SOURCE_PATH.point_at_distance(distance)
            for distance in distances
        )
    )


def output_distances(path: RoutePath, spacing_m: int) -> list[float]:
    distances = list(range(0, TOTAL_ROUTE_DISTANCE_M, spacing_m))

    if distances[-1] != TOTAL_ROUTE_DISTANCE_M:
        distances.append(TOTAL_ROUTE_DISTANCE_M)

    return [min(float(distance), path.total_distance_m) for distance in distances]


def point_from_frame(frame: dict[str, float], prefix: str) -> RoutePoint:
    return RoutePoint(
        frame[f"{prefix}_lat"],
        frame[f"{prefix}_lon"],
        frame[f"{prefix}_altitude"],
        0.0,
    )


def geographic_distance(first: RoutePoint, second: RoutePoint) -> float:
    return BaseCamera.distance_between(
        (first.latitude, first.longitude, first.elevation),
        (second.latitude, second.longitude, second.elevation),
    )


def shortest_angle_difference(first: float, second: float) -> float:
    return abs((second - first + 180.0) % 360.0 - 180.0)


def maximum_pairwise(values, difference):
    return max(
        difference(first, second)
        for first in values
        for second in values
    )


def frame_metrics(frame: dict[str, float]) -> dict[str, float | RoutePoint]:
    camera = point_from_frame(frame, "camera")
    runner = point_from_frame(frame, "runner")
    target = point_from_frame(frame, "target")
    center = point_from_frame(frame, "center")

    return {
        "camera": camera,
        "runner": runner,
        "target": target,
        "center": center,
        "camera_to_runner_lag_m": geographic_distance(camera, runner),
        "camera_to_target_m": geographic_distance(camera, target),
        "bearing": frame["bearing"],
        "camera_altitude": frame["camera_altitude"],
        "physical_pitch": frame["physical_pitch"],
    }


def build_unified_results(policy: PhysicalCameraPolicy):
    results = {}

    for spacing_m in SPACINGS_M:
        path = build_sampled_path(spacing_m)
        distances = output_distances(path, spacing_m)
        frames = PhysicalCameraTrajectory(path, policy).build_frames(distances)
        frames_by_distance = {
            round(distance): frame
            for distance, frame in zip(distances, frames)
        }
        results[spacing_m] = {
            checkpoint: frame_metrics(frames_by_distance[checkpoint])
            for checkpoint in CHECKPOINTS_M
        }

    return results


def collect_variances(results) -> dict[str, float]:
    variances = {
        "camera_position_m": 0.0,
        "camera_to_runner_lag_m": 0.0,
        "camera_to_target_m": 0.0,
        "target_position_m": 0.0,
        "center_position_m": 0.0,
        "bearing_degrees": 0.0,
        "camera_altitude_m": 0.0,
        "physical_pitch_degrees": 0.0,
    }

    for checkpoint in CHECKPOINTS_M:
        values = [
            results[spacing_m][checkpoint]
            for spacing_m in SPACINGS_M
        ]
        variances["camera_position_m"] = max(
            variances["camera_position_m"],
            maximum_pairwise(
                [value["camera"] for value in values],
                geographic_distance,
            ),
        )
        variances["camera_to_runner_lag_m"] = max(
            variances["camera_to_runner_lag_m"],
            max(value["camera_to_runner_lag_m"] for value in values)
            - min(value["camera_to_runner_lag_m"] for value in values),
        )
        variances["camera_to_target_m"] = max(
            variances["camera_to_target_m"],
            max(value["camera_to_target_m"] for value in values)
            - min(value["camera_to_target_m"] for value in values),
        )
        variances["target_position_m"] = max(
            variances["target_position_m"],
            maximum_pairwise(
                [value["target"] for value in values],
                geographic_distance,
            ),
        )
        variances["center_position_m"] = max(
            variances["center_position_m"],
            maximum_pairwise(
                [value["center"] for value in values],
                geographic_distance,
            ),
        )
        variances["bearing_degrees"] = max(
            variances["bearing_degrees"],
            maximum_pairwise(
                [value["bearing"] for value in values],
                shortest_angle_difference,
            ),
        )
        variances["camera_altitude_m"] = max(
            variances["camera_altitude_m"],
            max(value["camera_altitude"] for value in values)
            - min(value["camera_altitude"] for value in values),
        )
        variances["physical_pitch_degrees"] = max(
            variances["physical_pitch_degrees"],
            max(value["physical_pitch"] for value in values)
            - min(value["physical_pitch"] for value in values),
        )

    return variances


def assert_tolerances(variances: dict[str, float]) -> None:
    for metric, tolerance in TOLERANCES.items():
        assert variances[metric] <= tolerance, (
            f"{metric} variance {variances[metric]:.3f} exceeds "
            f"{tolerance:.3f}"
        )


def legacy_control(policy: PhysicalCameraPolicy, spacing_m: int):
    """Compact control: point-index target and fixed per-frame smoothing."""

    path = build_sampled_path(spacing_m)
    distances = output_distances(path, spacing_m)
    segment_count = len(distances) - 1
    mean_spacing_m = path.total_distance_m / segment_count
    look_ahead_points = max(1, int(policy.look_ahead_m / mean_spacing_m))
    camera_lat = camera_lon = camera_altitude = bearing = None
    results = {}

    for index, runner_distance_m in enumerate(distances):
        runner = path.point_at_distance(runner_distance_m)
        desired_bearing = path.bearing_at_distance(runner_distance_m, 50.0)
        desired_lat, desired_lon = BaseCamera.offset_point(
            runner.latitude,
            runner.longitude,
            (desired_bearing + 180.0) % 360.0,
            policy.rear_offset_m,
        )
        desired_altitude = runner.elevation + policy.height_m

        if camera_lat is None:
            camera_lat = desired_lat
            camera_lon = desired_lon
            camera_altitude = desired_altitude
            bearing = desired_bearing
        else:
            camera_lat = BaseCamera.smooth_value(camera_lat, desired_lat, 0.08)
            camera_lon = PhysicalCameraTrajectory._smooth_longitude(
                camera_lon,
                desired_lon,
                0.08,
            )
            camera_altitude = BaseCamera.smooth_value(
                camera_altitude,
                desired_altitude,
                0.08,
            )
            bearing = BaseCamera.smooth_angle(bearing, desired_bearing, 0.06)

        target_index = min(index + look_ahead_points, segment_count)
        target = path.point_at_distance(path.distance_at_index(target_index))
        target_altitude = target.elevation + 10.0
        target_distance_m = target.distance_m - runner.distance_m
        physical_pitch = math.degrees(math.atan2(
            BaseCamera.distance_between(
                (camera_lat, camera_lon, 0.0),
                (target.latitude, target.longitude, 0.0),
            ),
            camera_altitude - target_altitude,
        ))

        if round(runner_distance_m) in CHECKPOINTS_M:
            results[round(runner_distance_m)] = {
                "camera": RoutePoint(camera_lat, camera_lon, camera_altitude, 0.0),
                "target_distance_m": target_distance_m,
                "physical_pitch": physical_pitch,
                "bearing": bearing,
            }

    return results


def legacy_variances(policy: PhysicalCameraPolicy):
    results = {
        spacing_m: legacy_control(policy, spacing_m)
        for spacing_m in SPACINGS_M
    }
    camera_position_m = 0.0
    target_distance_m = 0.0
    physical_pitch_degrees = 0.0
    bearing_degrees = 0.0

    for checkpoint in CHECKPOINTS_M:
        values = [results[spacing_m][checkpoint] for spacing_m in SPACINGS_M]
        camera_position_m = max(
            camera_position_m,
            maximum_pairwise(
                [value["camera"] for value in values],
                geographic_distance,
            ),
        )
        target_distance_m = max(
            target_distance_m,
            max(value["target_distance_m"] for value in values)
            - min(value["target_distance_m"] for value in values),
        )
        physical_pitch_degrees = max(
            physical_pitch_degrees,
            max(value["physical_pitch"] for value in values)
            - min(value["physical_pitch"] for value in values),
        )
        bearing_degrees = max(
            bearing_degrees,
            maximum_pairwise(
                [value["bearing"] for value in values],
                shortest_angle_difference,
            ),
        )

    return {
        "camera_position_m": camera_position_m,
        "target_distance_m": target_distance_m,
        "bearing_degrees": bearing_degrees,
        "physical_pitch_degrees": physical_pitch_degrees,
    }


def report(policy: PhysicalCameraPolicy, results, variances, control):
    print(f"{policy.name.upper()} UNIFIED_PHYSICAL_TRAJECTORY")

    for spacing_m in SPACINGS_M:
        metrics = results[spacing_m][CHECKPOINTS_M[-1]]
        print(
            f"  spacing={spacing_m:>3}m"
            f" camera_runner_lag={metrics['camera_to_runner_lag_m']:.3f}m"
            f" camera_target={metrics['camera_to_target_m']:.3f}m"
            f" bearing={metrics['bearing']:.3f}deg"
            f" altitude={metrics['camera_altitude']:.3f}m"
            f" pitch={metrics['physical_pitch']:.3f}deg"
        )

    print(
        "  maximum_variance "
        + " ".join(
            f"{name}={value:.3f}"
            for name, value in variances.items()
        )
    )
    print(
        "  legacy_control_variance "
        + " ".join(
            f"{name}={value:.3f}"
            for name, value in control.items()
        )
    )


def main():
    started_at = time.perf_counter()

    for policy in (CHASE_POLICY, WIDE_POLICY):
        results = build_unified_results(policy)
        variances = collect_variances(results)
        assert_tolerances(variances)
        control = legacy_variances(policy)
        report(policy, results, variances, control)

    elapsed_seconds = time.perf_counter() - started_at
    print(
        "Unified physical trajectory prototype passed "
        f"in {elapsed_seconds:.3f}s."
    )


if __name__ == "__main__":
    main()
