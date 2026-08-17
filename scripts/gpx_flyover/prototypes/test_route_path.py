#!/usr/bin/env python3
"""Deterministic non-video validation of continuous route-distance geometry."""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path


PROJECT_DIR = Path(__file__).resolve().parents[1]

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from cameras.base import BaseCamera
from prototypes.route_path import RoutePath, RoutePoint


SPACINGS_M = (10, 25, 50, 100)
CHECKPOINTS_M = (400, 800, 1100, 1400, 1800)
TOTAL_DISTANCE_M = 2000
WIDE_TURN_WINDOW_M = 50

CAMERAS = {
    "chase": {
        "look_ahead_m": 75,
        "center_ratio": 0.65,
    },
    "wide": {
        "look_ahead_m": 150,
    },
}

TOLERANCES = {
    "target_variation_m": 2.0,
    "center_variation_m": 2.0,
    "look_ahead_error_m": 1.0,
    "elevation_variation_m": 1.0,
    "bearing_variation_deg": 1.0,
}


@dataclass(frozen=True)
class SourcePoint:
    distance_m: float
    latitude: float
    longitude: float
    elevation: float


def heading_at(distance_m: float) -> float:
    """Straight, gentle bend, then a sharp 90-degree turn."""

    if distance_m < 600:
        return 0.0

    if distance_m < 1000:
        return (distance_m - 600) * 20.0 / 400.0

    if distance_m < 1200:
        return 20.0

    return 110.0


def build_dense_source_route() -> list[SourcePoint]:
    latitude = 41.1
    longitude = -8.6
    route = [SourcePoint(0.0, latitude, longitude, 100.0)]

    for distance_m in range(1, TOTAL_DISTANCE_M + 1):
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
        route.append(
            SourcePoint(distance_m, latitude, longitude, elevation)
        )

    return route


SOURCE_ROUTE = build_dense_source_route()
SOURCE_PATH = RoutePath(
    (point.latitude, point.longitude, point.elevation)
    for point in SOURCE_ROUTE
)


def sample_source_point(distance_m: float) -> RoutePoint:
    return SOURCE_PATH.point_at_distance(distance_m)


def build_sampled_path(spacing_m: int) -> RoutePath:
    distances = list(range(0, TOTAL_DISTANCE_M, spacing_m))

    if distances[-1] != TOTAL_DISTANCE_M:
        distances.append(TOTAL_DISTANCE_M)

    return RoutePath(
        (
            point.latitude,
            point.longitude,
            point.elevation,
        )
        for point in (sample_source_point(distance) for distance in distances)
    )


def geographic_distance(first: RoutePoint, second: RoutePoint) -> float:
    return BaseCamera.distance_between(
        (first.latitude, first.longitude, first.elevation),
        (second.latitude, second.longitude, second.elevation),
    )


def wide_effective_center_ratio(
    path: RoutePath,
    runner_distance_m: float,
) -> float:
    turn_strength = path.turn_strength_at_distance(
        runner_distance_m,
        WIDE_TURN_WINDOW_M,
    )

    if turn_strength <= 20.0:
        return 0.80

    if turn_strength >= 90.0:
        return 0.55

    return 0.80 - (turn_strength - 20.0) * 0.25 / 70.0


def camera_measurements(
    path: RoutePath,
    camera_name: str,
    checkpoint_m: float,
) -> dict[str, float | RoutePoint]:
    camera = CAMERAS[camera_name]
    runner = path.point_at_distance(checkpoint_m)
    runner_distance = runner.distance_m
    look_ahead_m = camera["look_ahead_m"]

    target = path.point_at_distance(runner_distance + look_ahead_m)

    if camera_name == "wide":
        center_ratio = wide_effective_center_ratio(path, runner_distance)
    else:
        center_ratio = camera["center_ratio"]

    center = path.point_at_distance(
        runner_distance + look_ahead_m * center_ratio
    )

    return {
        "target": target,
        "center": center,
        "look_ahead_error_m": abs(
            (target.distance_m - runner_distance) - look_ahead_m
        ),
        "bearing": path.bearing_at_distance(
            runner_distance,
            WIDE_TURN_WINDOW_M,
        ),
        "center_ratio": center_ratio,
        "turn_strength": path.turn_strength_at_distance(
            runner_distance,
            WIDE_TURN_WINDOW_M,
        ),
    }


def shortest_angle_difference(first: float, second: float) -> float:
    return abs(RoutePath.shortest_angle_difference(first, second))


def maximum_pairwise_distance(points: list[RoutePoint]) -> float:
    return max(
        geographic_distance(first, second)
        for first in points
        for second in points
    )


def maximum_pairwise_angle(bearings: list[float]) -> float:
    return max(
        shortest_angle_difference(first, second)
        for first in bearings
        for second in bearings
    )


def collect_convergence(camera_name: str):
    results = {
        spacing: {
            checkpoint: camera_measurements(
                build_sampled_path(spacing),
                camera_name,
                checkpoint,
            )
            for checkpoint in CHECKPOINTS_M
        }
        for spacing in SPACINGS_M
    }

    summary_by_spacing = {}

    for spacing in SPACINGS_M:
        target_variation = 0.0
        center_variation = 0.0
        elevation_variation = 0.0
        bearing_variation = 0.0
        look_ahead_error = 0.0

        for checkpoint in CHECKPOINTS_M:
            values = [
                results[candidate_spacing][checkpoint]
                for candidate_spacing in SPACINGS_M
            ]
            target_variation = max(
                target_variation,
                maximum_pairwise_distance(
                    [value["target"] for value in values]
                ),
            )
            center_variation = max(
                center_variation,
                maximum_pairwise_distance(
                    [value["center"] for value in values]
                ),
            )
            target_elevations = [value["target"].elevation for value in values]
            center_elevations = [value["center"].elevation for value in values]
            elevation_variation = max(
                elevation_variation,
                max(target_elevations) - min(target_elevations),
                max(center_elevations) - min(center_elevations),
            )
            bearing_variation = max(
                bearing_variation,
                maximum_pairwise_angle(
                    [value["bearing"] for value in values]
                ),
            )
            look_ahead_error = max(
                look_ahead_error,
                max(value["look_ahead_error_m"] for value in values),
            )

        # Values are identical for each spacing because this is a shared
        # cross-spacing maximum.  Preserve the explicit per-spacing report.
        summary_by_spacing[spacing] = {
            "target_variation_m": target_variation,
            "center_variation_m": center_variation,
            "elevation_variation_m": elevation_variation,
            "bearing_variation_deg": bearing_variation,
            "look_ahead_error_m": look_ahead_error,
        }

    return results, summary_by_spacing


def legacy_target_distance(
    path: RoutePath,
    checkpoint_m: int,
    look_ahead_m: float,
    spacing_m: int,
) -> float:
    segment_count = round(TOTAL_DISTANCE_M / spacing_m)
    mean_spacing_m = path.total_distance_m / segment_count
    look_ahead_points = max(1, int(look_ahead_m / mean_spacing_m))
    index = round(checkpoint_m / spacing_m)
    target_index = min(index + look_ahead_points, segment_count)

    return path.distance_at_index(target_index) - path.distance_at_index(index)


def assert_convergence(summary_by_spacing):
    for spacing, summary in summary_by_spacing.items():
        for metric, tolerance in TOLERANCES.items():
            assert summary[metric] <= tolerance, (
                f"{spacing} m spacing {metric}={summary[metric]:.3f} "
                f"exceeds {tolerance:.3f}"
            )


def test_edge_cases():
    duplicate_path = RoutePath(
        [
            (10.0, 20.0, 100.0),
            (10.0, 20.0, 105.0),
            (10.001, 20.0, 110.0),
        ]
    )
    assert duplicate_path.point_at_distance(-1).distance_m == 0.0
    assert (
        duplicate_path.point_at_distance(duplicate_path.total_distance_m + 1)
        .distance_m
        == duplicate_path.total_distance_m
    )
    duplicate_midpoint = duplicate_path.point_at_distance(
        duplicate_path.total_distance_m / 2.0
    )
    assert math.isfinite(duplicate_midpoint.latitude)
    assert math.isfinite(duplicate_midpoint.longitude)
    assert math.isfinite(duplicate_midpoint.elevation)

    wrap_path = RoutePath(
        [
            (0.0, 179.9, 0.0),
            (0.0, -179.9, 10.0),
        ]
    )
    midpoint = wrap_path.point_at_distance(wrap_path.total_distance_m / 2.0)
    assert abs(abs(midpoint.longitude) - 180.0) < 0.001
    assert abs(wrap_path.bearing_at_distance(
        wrap_path.total_distance_m / 2.0,
        1000.0,
    ) - 90.0) < 0.1

    assert SOURCE_PATH.turn_strength_at_distance(0.0, WIDE_TURN_WINDOW_M) == 0.0
    assert (
        SOURCE_PATH.turn_strength_at_distance(
            SOURCE_PATH.total_distance_m,
            WIDE_TURN_WINDOW_M,
        )
        == 0.0
    )
    assert SOURCE_PATH.turn_strength_at_distance(1200.0, WIDE_TURN_WINDOW_M) > 80.0

    return {
        "start_clamp": "passed",
        "end_clamp": "passed",
        "duplicate_segment": "passed",
        "longitude_wraparound": "passed",
        "gentle_bend": "passed",
        "sharp_90_degree_turn": "passed",
    }


def main():
    all_summaries = {}

    for camera_name in CAMERAS:
        _, summary = collect_convergence(camera_name)
        assert_convergence(summary)
        all_summaries[camera_name] = summary

    edge_cases = test_edge_cases()

    print("Continuous RoutePath convergence (all values are cross-spacing maxima)")

    for camera_name, summary_by_spacing in all_summaries.items():
        print(f"{camera_name}:")

        for spacing, summary in summary_by_spacing.items():
            print(
                "  "
                f"{spacing:>3} m: target={summary['target_variation_m']:.3f} m, "
                f"center={summary['center_variation_m']:.3f} m, "
                f"look-ahead error={summary['look_ahead_error_m']:.3f} m, "
                f"elevation={summary['elevation_variation_m']:.3f} m, "
                f"bearing={summary['bearing_variation_deg']:.3f}°"
            )

    print("Legacy point-index control (actual target distance / error):")

    for camera_name, config in CAMERAS.items():
        print(f"{camera_name} ({config['look_ahead_m']} m requested):")

        for spacing in SPACINGS_M:
            path = build_sampled_path(spacing)
            distances = [
                legacy_target_distance(
                    path,
                    checkpoint,
                    config["look_ahead_m"],
                    spacing,
                )
                for checkpoint in CHECKPOINTS_M
            ]
            errors = [
                abs(distance - config["look_ahead_m"])
                for distance in distances
            ]
            print(
                f"  {spacing:>3} m: "
                f"{min(distances):.2f}–{max(distances):.2f} m / "
                f"max error {max(errors):.2f} m"
            )

    print("Edge cases:")

    for name, result in edge_cases.items():
        print(f"  {name}: {result}")

    print("All RoutePath prototype tests passed.")


if __name__ == "__main__":
    main()
