#!/usr/bin/env python3
"""Pure-Python continuity analysis for the real unified Chase trajectory."""

from __future__ import annotations

import bisect
import math
import sys
import time
from pathlib import Path


PROJECT_DIR = Path(__file__).resolve().parents[1]

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from cameras.base import BaseCamera
from prototypes.physical_trajectory import (
    CHASE_POLICY,
    PhysicalCameraTrajectory,
)
from prototypes.route_path import RoutePath
from prototypes.test_real_route_trajectory import (
    load_raw_gpx,
    resolve_gpx_path,
)


FRAME_COUNT = 60
DENSE_STEP_M = 1.0
VIEW_BEARING_WEIGHT_M_PER_DEGREE = 10.0
LOCAL_WINDOW_M = 50.0


def shortest_angle_delta(first: float, second: float) -> float:
    return (second - first + 180.0) % 360.0 - 180.0


def shortest_angle_difference(first: float, second: float) -> float:
    return abs(shortest_angle_delta(first, second))


def percentile(values: list[float], percentage: float) -> float:
    if not values:
        raise ValueError("cannot calculate a percentile of no values")

    ordered = sorted(values)
    position = percentage / 100.0 * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))

    if lower == upper:
        return ordered[lower]

    fraction = position - lower

    return ordered[lower] + fraction * (ordered[upper] - ordered[lower])


def uniform_distances(total_distance_m: float) -> list[float]:
    return [
        total_distance_m * index / (FRAME_COUNT - 1)
        for index in range(FRAME_COUNT)
    ]


def dense_distances(total_distance_m: float) -> list[float]:
    distances = [float(distance) for distance in range(int(total_distance_m))]

    if not distances or distances[-1] != total_distance_m:
        distances.append(total_distance_m)

    return distances


def view_bearing(frame: dict[str, float]) -> float:
    return BaseCamera.bearing_between(
        (frame["camera_lat"], frame["camera_lon"], 0.0),
        (frame["target_lat"], frame["target_lon"], 0.0),
    )


def camera_distance(first: dict[str, float], second: dict[str, float]) -> float:
    return BaseCamera.distance_between(
        (first["camera_lat"], first["camera_lon"], 0.0),
        (second["camera_lat"], second["camera_lon"], 0.0),
    )


def camera_target_distance(frame: dict[str, float]) -> float:
    return BaseCamera.distance_between(
        (frame["camera_lat"], frame["camera_lon"], 0.0),
        (frame["target_lat"], frame["target_lon"], 0.0),
    )


def interpolate_longitude(first: float, second: float, fraction: float) -> float:
    return (first + fraction * shortest_angle_delta(first, second) + 180.0) % 360.0 - 180.0


def interpolate_frame(first, second, fraction: float):
    frame = {}

    for prefix in ("camera", "target", "center", "runner"):
        frame[f"{prefix}_lat"] = (
            first[f"{prefix}_lat"]
            + fraction
            * (second[f"{prefix}_lat"] - first[f"{prefix}_lat"])
        )
        frame[f"{prefix}_lon"] = interpolate_longitude(
            first[f"{prefix}_lon"],
            second[f"{prefix}_lon"],
            fraction,
        )
        frame[f"{prefix}_altitude"] = (
            first[f"{prefix}_altitude"]
            + fraction
            * (
                second[f"{prefix}_altitude"]
                - first[f"{prefix}_altitude"]
            )
        )

    frame["bearing"] = (
        first["bearing"]
        + fraction * shortest_angle_delta(first["bearing"], second["bearing"])
    ) % 360.0
    frame["physical_pitch"] = (
        first["physical_pitch"]
        + fraction * (second["physical_pitch"] - first["physical_pitch"])
    )

    return frame


def sample_dense_frames(dense_route_distances, dense_frames, requested_distances):
    sampled = []

    for distance in requested_distances:
        index = bisect.bisect_right(dense_route_distances, distance) - 1

        if index < 0:
            sampled.append(dense_frames[0])
        elif index >= len(dense_frames) - 1:
            sampled.append(dense_frames[-1])
        else:
            lower_distance = dense_route_distances[index]
            upper_distance = dense_route_distances[index + 1]
            fraction = (
                (distance - lower_distance)
                / (upper_distance - lower_distance)
            )
            sampled.append(
                interpolate_frame(
                    dense_frames[index],
                    dense_frames[index + 1],
                    fraction,
                )
            )

    return sampled


def curvature_aware_distances(
    dense_route_distances,
    dense_frames,
    weight_m_per_degree=VIEW_BEARING_WEIGHT_M_PER_DEGREE,
):
    """Map equal video-time steps through view-bearing weighted route cost."""

    cumulative_cost = [0.0]

    for index in range(1, len(dense_frames)):
        route_step = (
            dense_route_distances[index]
            - dense_route_distances[index - 1]
        )
        view_delta = shortest_angle_difference(
            view_bearing(dense_frames[index - 1]),
            view_bearing(dense_frames[index]),
        )
        cumulative_cost.append(
            cumulative_cost[-1]
            + route_step
            + weight_m_per_degree * view_delta
        )

    output_distances = []
    total_cost = cumulative_cost[-1]

    for output_index in range(FRAME_COUNT):
        target_cost = total_cost * output_index / (FRAME_COUNT - 1)
        index = bisect.bisect_right(cumulative_cost, target_cost) - 1

        if index < 0:
            output_distances.append(dense_route_distances[0])
        elif index >= len(cumulative_cost) - 1:
            output_distances.append(dense_route_distances[-1])
        else:
            lower_cost = cumulative_cost[index]
            upper_cost = cumulative_cost[index + 1]
            fraction = (target_cost - lower_cost) / (upper_cost - lower_cost)
            output_distances.append(
                dense_route_distances[index]
                + fraction
                * (
                    dense_route_distances[index + 1]
                    - dense_route_distances[index]
                )
            )

    assert len(output_distances) == FRAME_COUNT
    assert output_distances[0] == dense_route_distances[0]
    assert output_distances[-1] == dense_route_distances[-1]
    assert all(
        second >= first
        for first, second in zip(output_distances, output_distances[1:])
    )

    return output_distances


def frame_metrics(distances, frames):
    metrics = []

    for index, (distance, frame) in enumerate(zip(distances, frames)):
        entry = {
            "distance_m": distance,
            "frame": frame,
            "trajectory_bearing": frame["bearing"],
            "view_bearing": view_bearing(frame),
            "physical_pitch": frame["physical_pitch"],
            "camera_target_distance": camera_target_distance(frame),
        }

        if index:
            previous = metrics[-1]
            entry["previous_distance_m"] = previous["distance_m"]
            entry["previous_view_bearing"] = previous["view_bearing"]
            entry["previous_trajectory_bearing"] = previous[
                "trajectory_bearing"
            ]
            entry["view_bearing_delta"] = shortest_angle_difference(
                previous["view_bearing"], entry["view_bearing"]
            )
            entry["trajectory_bearing_delta"] = shortest_angle_difference(
                previous["trajectory_bearing"],
                entry["trajectory_bearing"],
            )
            entry["camera_displacement"] = camera_distance(
                previous["frame"], frame
            )
            entry["physical_pitch_delta"] = abs(
                previous["physical_pitch"] - entry["physical_pitch"]
            )

        metrics.append(entry)

    return metrics


def summarize_strategy(name, distances, frames):
    metrics = frame_metrics(distances, frames)
    transitions = metrics[1:]
    maximum_view = max(transitions, key=lambda item: item["view_bearing_delta"])
    maximum_trajectory = max(
        transitions,
        key=lambda item: item["trajectory_bearing_delta"],
    )
    route_steps = [
        second - first
        for first, second in zip(distances, distances[1:])
    ]

    return {
        "name": name,
        "distances": distances,
        "frames": frames,
        "metrics": metrics,
        "maximum_view_bearing_delta": maximum_view["view_bearing_delta"],
        "p95_view_bearing_delta": percentile(
            [item["view_bearing_delta"] for item in transitions], 95
        ),
        "maximum_trajectory_bearing_delta": maximum_trajectory[
            "trajectory_bearing_delta"
        ],
        "p95_trajectory_bearing_delta": percentile(
            [item["trajectory_bearing_delta"] for item in transitions], 95
        ),
        "maximum_camera_displacement": max(
            item["camera_displacement"] for item in transitions
        ),
        "maximum_physical_pitch_delta": max(
            item["physical_pitch_delta"] for item in transitions
        ),
        "largest_view_transition": maximum_view,
        "route_step_min": min(route_steps),
        "route_step_max": max(route_steps),
        "route_step_mean": sum(route_steps) / len(route_steps),
        "route_step_p95": percentile(route_steps, 95),
    }


def frame_state_difference(first, second):
    return {
        "camera_position_m": camera_distance(first, second),
        "target_position_m": BaseCamera.distance_between(
            (first["target_lat"], first["target_lon"], 0.0),
            (second["target_lat"], second["target_lon"], 0.0),
        ),
        "bearing_degrees": shortest_angle_difference(
            first["bearing"], second["bearing"]
        ),
        "physical_pitch_degrees": abs(
            first["physical_pitch"] - second["physical_pitch"]
        ),
    }


def dense_reference_comparison(direct_frames, dense_frames):
    maxima = {
        "camera_position_m": 0.0,
        "target_position_m": 0.0,
        "bearing_degrees": 0.0,
        "physical_pitch_degrees": 0.0,
    }

    for direct, dense in zip(direct_frames, dense_frames):
        differences = frame_state_difference(direct, dense)

        for key, value in differences.items():
            maxima[key] = max(maxima[key], value)

    assert maxima["camera_position_m"] <= 0.05
    assert maxima["target_position_m"] <= 0.05
    assert maxima["bearing_degrees"] <= 0.05
    assert maxima["physical_pitch_degrees"] <= 0.05

    return maxima


def local_context(
    route,
    raw_cumulative_distances,
    start_distance_m,
    distance_m,
    frame,
):
    nearest_index = min(
        max(bisect.bisect_left(raw_cumulative_distances, distance_m), 1),
        len(raw_cumulative_distances) - 1,
    )
    local_spacings = [
        raw_cumulative_distances[index]
        - raw_cumulative_distances[index - 1]
        for index in range(
            max(1, nearest_index - 2),
            min(len(raw_cumulative_distances), nearest_index + 3),
        )
    ]
    before = route.point_at_distance(max(0.0, distance_m - LOCAL_WINDOW_M))
    after = route.point_at_distance(
        min(route.total_distance_m, distance_m + LOCAL_WINDOW_M)
    )
    interval_turn_strength = max(
        route.turn_strength_at_distance(sample_distance, LOCAL_WINDOW_M)
        for sample_distance in range(
            math.floor(start_distance_m),
            math.ceil(distance_m) + 1,
        )
    )

    return {
        "turn_strength": route.turn_strength_at_distance(
            distance_m, LOCAL_WINDOW_M
        ),
        "interval_turn_strength": interval_turn_strength,
        "local_spacing_m": sum(local_spacings) / len(local_spacings),
        "elevation_change_m": after.elevation - before.elevation,
        "start_end_distance_m": min(
            distance_m, route.total_distance_m - distance_m
        ),
        "camera_target_distance_m": camera_target_distance(frame),
    }


def report_strategy(summary, route, raw_cumulative_distances):
    transition = summary["largest_view_transition"]
    context = local_context(
        route,
        raw_cumulative_distances,
        transition["previous_distance_m"],
        transition["distance_m"],
        transition["frame"],
    )
    print(
        f"{summary['name']}: "
        f"max-view={summary['maximum_view_bearing_delta']:.3f}° "
        f"p95-view={summary['p95_view_bearing_delta']:.3f}° "
        f"max-trajectory={summary['maximum_trajectory_bearing_delta']:.3f}° "
        f"p95-trajectory={summary['p95_trajectory_bearing_delta']:.3f}° "
        f"max-camera-displacement={summary['maximum_camera_displacement']:.3f}m "
        f"max-pitch-delta={summary['maximum_physical_pitch_delta']:.3f}°"
    )
    print(
        "  route steps: "
        f"min={summary['route_step_min']:.3f}m "
        f"max={summary['route_step_max']:.3f}m "
        f"mean={summary['route_step_mean']:.3f}m "
        f"p95={summary['route_step_p95']:.3f}m"
    )
    print(
        "  largest view jump ends at "
        f"{transition['distance_m']:.3f}m "
        f"({100 * transition['distance_m'] / route.total_distance_m:.1f}%): "
        f"turn={context['turn_strength']:.3f}°, "
        f"interval-turn-max={context['interval_turn_strength']:.3f}°, "
        f"local-spacing={context['local_spacing_m']:.3f}m, "
        f"elevation-change={context['elevation_change_m']:.3f}m, "
        f"endpoint-distance={context['start_end_distance_m']:.3f}m, "
        f"camera-target={context['camera_target_distance_m']:.3f}m"
    )
    print(
        "  bearing transition: "
        f"view={transition['previous_view_bearing']:.3f}°→"
        f"{transition['view_bearing']:.3f}° "
        f"trajectory={transition['previous_trajectory_bearing']:.3f}°→"
        f"{transition['trajectory_bearing']:.3f}° "
        f"over {transition['distance_m'] - transition['previous_distance_m']:.3f}m"
    )


def main():
    started_at = time.perf_counter()
    gpx_path = resolve_gpx_path()
    raw_points = load_raw_gpx(gpx_path)
    route = RoutePath(raw_points)
    raw_cumulative_distances = [
        route.distance_at_index(index)
        for index in range(len(raw_points))
    ]
    uniform = uniform_distances(route.total_distance_m)

    direct_frames = PhysicalCameraTrajectory(route, CHASE_POLICY).build_frames(
        uniform
    )
    direct = summarize_strategy("A direct uniform 60-frame", uniform, direct_frames)

    canonical_distances = dense_distances(route.total_distance_m)
    canonical_frames = PhysicalCameraTrajectory(route, CHASE_POLICY).build_frames(
        canonical_distances
    )
    dense_sample_frames = sample_dense_frames(
        canonical_distances,
        canonical_frames,
        uniform,
    )
    dense = summarize_strategy(
        "B dense canonical then uniform sample",
        uniform,
        dense_sample_frames,
    )
    dense_differences = dense_reference_comparison(
        direct_frames,
        dense_sample_frames,
    )

    curvature_distances = curvature_aware_distances(
        canonical_distances,
        canonical_frames,
    )
    curvature_frames = sample_dense_frames(
        canonical_distances,
        canonical_frames,
        curvature_distances,
    )
    curvature = summarize_strategy(
        "C experimental view-bearing-weighted route-time mapping",
        curvature_distances,
        curvature_frames,
    )

    print(f"GPX: {gpx_path}")
    print(f"Route distance: {route.total_distance_m:.3f}m")
    print(
        "Curvature weight: "
        f"{VIEW_BEARING_WEIGHT_M_PER_DEGREE:.1f}m per degree of "
        "dense physical view-bearing change"
    )
    report_strategy(direct, route, raw_cumulative_distances)
    report_strategy(dense, route, raw_cumulative_distances)
    print(
        "A vs B state maximums: "
        + " ".join(
            f"{key}={value:.6f}"
            for key, value in dense_differences.items()
        )
    )
    report_strategy(curvature, route, raw_cumulative_distances)
    print(
        "Mapper preserves geometry by sampling the same canonical trajectory; "
        "only the route-distance-to-output-time mapping changes."
    )
    print(
        "Continuity diagnostic passed in "
        f"{time.perf_counter() - started_at:.3f}s."
    )


if __name__ == "__main__":
    main()
