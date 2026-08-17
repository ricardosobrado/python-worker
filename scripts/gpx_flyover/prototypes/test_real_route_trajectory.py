#!/usr/bin/env python3
"""Pure-Python duration/resampling diagnostic for the real uploaded GPX."""

from __future__ import annotations

import bisect
import math
import sys
import time
import xml.etree.ElementTree as ElementTree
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


FILE_ID = "03ee3dc1-c01c-477a-ba6f-af5a69d6c085"
FILENAME = "20260808_185201.gpx"
FRAME_COUNTS = (60, 180, 360)
PAIRINGS = ((60, 180), (180, 360), (60, 360))
CHECKPOINT_PERCENTAGES = tuple(range(0, 101, 5))

TOLERANCES = {
    "camera_position_m": 5.0,
    "target_position_m": 2.0,
    "center_position_m": 2.0,
    "bearing_degrees": 2.0,
    "camera_altitude_m": 2.0,
    "physical_pitch_degrees": 1.0,
}


def resolve_gpx_path() -> Path:
    candidates = (
        Path("/data/uploads") / FILE_ID / FILENAME,
        PROJECT_DIR.parents[1] / "data" / "uploads" / FILE_ID / FILENAME,
    )

    for candidate in candidates:
        if candidate.is_file():
            return candidate

    raise FileNotFoundError(
        "Could not resolve uploaded GPX. Checked: "
        + ", ".join(str(candidate) for candidate in candidates)
    )


def load_raw_gpx(path: Path) -> list[tuple[float, float, float]]:
    root = ElementTree.parse(path).getroot()
    points = []

    for point in root.iter():
        if point.tag.rsplit("}", 1)[-1] != "trkpt":
            continue

        elevation = 0.0

        for child in point:
            if child.tag.rsplit("}", 1)[-1] == "ele" and child.text:
                elevation = float(child.text)
                break

        points.append(
            (
                float(point.attrib["lat"]),
                float(point.attrib["lon"]),
                elevation,
            )
        )

    if len(points) < 2:
        raise ValueError("GPX file does not contain enough track points")

    return points


def linspace_distances(total_distance_m: float, count: int) -> list[float]:
    if count < 2:
        raise ValueError("frame count must be at least two")

    return [total_distance_m * index / (count - 1) for index in range(count)]


def merge_distances(*distance_sequences: list[float]) -> list[float]:
    """Merge logically identical distances despite harmless float noise."""

    return sorted({round(distance, 9) for sequence in distance_sequences for distance in sequence})


def shortest_longitude_interpolation(
    first: float,
    second: float,
    fraction: float,
) -> float:
    delta = (second - first + 180.0) % 360.0 - 180.0

    return (first + fraction * delta + 180.0) % 360.0 - 180.0


def shortest_angle_difference(first: float, second: float) -> float:
    return abs((second - first + 180.0) % 360.0 - 180.0)


def geographic_distance(first: dict[str, float], second: dict[str, float], prefix: str) -> float:
    return BaseCamera.distance_between(
        (first[f"{prefix}_lat"], first[f"{prefix}_lon"], 0.0),
        (second[f"{prefix}_lat"], second[f"{prefix}_lon"], 0.0),
    )


def horizontal_distance(frame: dict[str, float], first: str, second: str) -> float:
    return BaseCamera.distance_between(
        (frame[f"{first}_lat"], frame[f"{first}_lon"], 0.0),
        (frame[f"{second}_lat"], frame[f"{second}_lon"], 0.0),
    )


def frame_metrics(frame: dict[str, float]) -> dict[str, float]:
    return {
        "camera_to_runner_m": horizontal_distance(frame, "camera", "runner"),
        "camera_to_target_m": horizontal_distance(frame, "camera", "target"),
        "bearing": frame["bearing"],
        "camera_altitude": frame["camera_altitude"],
        "physical_pitch": frame["physical_pitch"],
    }


def metric_delta(first: dict[str, float], second: dict[str, float]) -> dict[str, float]:
    return {
        "camera_position_m": geographic_distance(first, second, "camera"),
        "camera_to_runner_m": abs(
            horizontal_distance(first, "camera", "runner")
            - horizontal_distance(second, "camera", "runner")
        ),
        "camera_to_target_m": abs(
            horizontal_distance(first, "camera", "target")
            - horizontal_distance(second, "camera", "target")
        ),
        "target_position_m": geographic_distance(first, second, "target"),
        "center_position_m": geographic_distance(first, second, "center"),
        "bearing_degrees": shortest_angle_difference(
            first["bearing"], second["bearing"]
        ),
        "camera_altitude_m": abs(
            first["camera_altitude"] - second["camera_altitude"]
        ),
        "physical_pitch_degrees": abs(
            first["physical_pitch"] - second["physical_pitch"]
        ),
    }


def maximum_consecutive_bearing_change(frames: list[dict[str, float]]) -> float:
    return max(
        shortest_angle_difference(first["bearing"], second["bearing"])
        for first, second in zip(frames, frames[1:])
    )


def build_unified_case(
    route: RoutePath,
    policy: PhysicalCameraPolicy,
    frame_count: int,
    checkpoints: list[float],
):
    requested_distances = linspace_distances(route.total_distance_m, frame_count)
    merged_distances = merge_distances(requested_distances, checkpoints)
    started_at = time.perf_counter()
    merged_frames = PhysicalCameraTrajectory(route, policy).build_frames(
        merged_distances
    )
    elapsed_seconds = time.perf_counter() - started_at
    frames_by_distance = {
        round(distance, 9): frame
        for distance, frame in zip(merged_distances, merged_frames)
    }
    requested_frames = [
        frames_by_distance[round(distance, 9)]
        for distance in requested_distances
    ]
    checkpoint_frames = {
        checkpoint: frames_by_distance[round(checkpoint, 9)]
        for checkpoint in checkpoints
    }

    return {
        "runtime_seconds": elapsed_seconds,
        "requested_distances": requested_distances,
        "requested_frames": requested_frames,
        "checkpoint_frames": checkpoint_frames,
        "stats": {
            "pitch_min": min(frame["physical_pitch"] for frame in requested_frames),
            "pitch_max": max(frame["physical_pitch"] for frame in requested_frames),
            "camera_target_min": min(
                horizontal_distance(frame, "camera", "target")
                for frame in requested_frames
            ),
            "camera_target_max": max(
                horizontal_distance(frame, "camera", "target")
                for frame in requested_frames
            ),
            "camera_runner_min": min(
                horizontal_distance(frame, "camera", "runner")
                for frame in requested_frames
            ),
            "camera_runner_max": max(
                horizontal_distance(frame, "camera", "runner")
                for frame in requested_frames
            ),
            "max_frame_bearing_change": maximum_consecutive_bearing_change(
                requested_frames
            ),
            "pitch_above_60": any(
                frame["physical_pitch"] > 60.0
                for frame in requested_frames
            ),
        },
    }


def checkpoint_insertion_variance(
    route: RoutePath,
    policy: PhysicalCameraPolicy,
    frame_count: int,
    case,
) -> float:
    """Verify diagnostic checkpoint requests do not materially alter frames."""

    raw_distances = linspace_distances(route.total_distance_m, frame_count)
    raw_frames = PhysicalCameraTrajectory(route, policy).build_frames(raw_distances)
    raw_by_distance = {
        round(distance, 9): frame
        for distance, frame in zip(raw_distances, raw_frames)
    }

    return max(
        metric_delta(
            raw_by_distance[round(distance, 9)],
            case["requested_frames"][index],
        )["camera_position_m"]
        for index, distance in enumerate(raw_distances)
    )


def pair_comparison(first_case, second_case, checkpoints: list[float]):
    maxima = {
        "camera_position_m": 0.0,
        "camera_to_runner_m": 0.0,
        "camera_to_target_m": 0.0,
        "target_position_m": 0.0,
        "center_position_m": 0.0,
        "bearing_degrees": 0.0,
        "camera_altitude_m": 0.0,
        "physical_pitch_degrees": 0.0,
    }
    camera_maximum_distance = 0.0
    camera_maximum_checkpoint = checkpoints[0]

    for checkpoint in checkpoints:
        delta = metric_delta(
            first_case["checkpoint_frames"][checkpoint],
            second_case["checkpoint_frames"][checkpoint],
        )

        for name, value in delta.items():
            maxima[name] = max(maxima[name], value)

        if delta["camera_position_m"] > camera_maximum_distance:
            camera_maximum_distance = delta["camera_position_m"]
            camera_maximum_checkpoint = checkpoint

    return maxima, camera_maximum_checkpoint


def assert_unified_tolerances(comparisons) -> None:
    for label, comparison in comparisons.items():
        for metric, tolerance in TOLERANCES.items():
            assert comparison[metric] <= tolerance, (
                f"{label} {metric}={comparison[metric]:.3f} exceeds "
                f"{tolerance:.3f}"
            )


def resample_points_by_index(
    raw_points: list[tuple[float, float, float]],
    canonical_distances: list[float],
    frame_count: int,
):
    """Match task.py's index-space interpolation without importing task.py."""

    resampled = []
    maximum_index = len(raw_points) - 1

    for frame_index in range(frame_count):
        source_index = maximum_index * frame_index / (frame_count - 1)
        lower_index = int(math.floor(source_index))
        upper_index = min(lower_index + 1, maximum_index)
        fraction = source_index - lower_index
        lower = raw_points[lower_index]
        upper = raw_points[upper_index]
        canonical_distance = (
            canonical_distances[lower_index]
            + fraction
            * (canonical_distances[upper_index] - canonical_distances[lower_index])
        )
        resampled.append({
            "lat": lower[0] + fraction * (upper[0] - lower[0]),
            "lon": shortest_longitude_interpolation(
                lower[1], upper[1], fraction
            ),
            "altitude": lower[2] + fraction * (upper[2] - lower[2]),
            "canonical_distance": canonical_distance,
        })

    return resampled


def legacy_factors(policy: PhysicalCameraPolicy) -> tuple[float, float, float]:
    if policy.name == "chase":
        return 0.10, 0.08, 0.10

    return 0.08, 0.06, 0.08


def interpolate_legacy_frame(first, second, fraction: float):
    interpolated = {}

    for prefix in ("camera", "target", "center", "runner"):
        interpolated[f"{prefix}_lat"] = (
            first[f"{prefix}_lat"]
            + fraction * (second[f"{prefix}_lat"] - first[f"{prefix}_lat"])
        )
        interpolated[f"{prefix}_lon"] = shortest_longitude_interpolation(
            first[f"{prefix}_lon"],
            second[f"{prefix}_lon"],
            fraction,
        )
        interpolated[f"{prefix}_altitude"] = (
            first[f"{prefix}_altitude"]
            + fraction
            * (
                second[f"{prefix}_altitude"]
                - first[f"{prefix}_altitude"]
            )
        )

    interpolated["bearing"] = (
        first["bearing"]
        + fraction
        * ((second["bearing"] - first["bearing"] + 180.0) % 360.0 - 180.0)
    ) % 360.0
    interpolated["physical_pitch"] = (
        first["physical_pitch"]
        + fraction
        * (second["physical_pitch"] - first["physical_pitch"])
    )

    return interpolated


def legacy_frame_at_checkpoint(frames, canonical_distances, checkpoint: float):
    index = bisect.bisect_right(canonical_distances, checkpoint) - 1

    if index < 0:
        return frames[0]

    if index >= len(frames) - 1:
        return frames[-1]

    lower_distance = canonical_distances[index]
    upper_distance = canonical_distances[index + 1]

    if upper_distance <= lower_distance:
        return frames[index]

    fraction = (checkpoint - lower_distance) / (upper_distance - lower_distance)

    return interpolate_legacy_frame(frames[index], frames[index + 1], fraction)


def build_legacy_case(
    route: RoutePath,
    raw_points: list[tuple[float, float, float]],
    canonical_distances: list[float],
    policy: PhysicalCameraPolicy,
    frame_count: int,
    checkpoints: list[float],
):
    """Production-style control, not a replacement for production cameras."""

    samples = resample_points_by_index(
        raw_points,
        canonical_distances,
        frame_count,
    )
    position_alpha, bearing_alpha, height_alpha = legacy_factors(policy)
    mean_spacing_m = route.total_distance_m / (frame_count - 1)
    look_ahead_points = max(1, int(policy.look_ahead_m / mean_spacing_m))
    camera_lat = camera_lon = camera_altitude = bearing = None
    frames = []

    for index, runner in enumerate(samples):
        next_index = min(index + 1, len(samples) - 1)
        previous_index = max(index - 1, 0)
        bearing_start = samples[previous_index]
        bearing_end = samples[next_index]
        desired_bearing = BaseCamera.bearing_between(
            (bearing_start["lat"], bearing_start["lon"], 0.0),
            (bearing_end["lat"], bearing_end["lon"], 0.0),
        )
        desired_camera_lat, desired_camera_lon = BaseCamera.offset_point(
            runner["lat"],
            runner["lon"],
            (desired_bearing + 180.0) % 360.0,
            policy.rear_offset_m,
        )
        desired_altitude = runner["altitude"] + policy.height_m

        if camera_lat is None:
            camera_lat = desired_camera_lat
            camera_lon = desired_camera_lon
            camera_altitude = desired_altitude
            bearing = desired_bearing
        else:
            camera_lat = BaseCamera.smooth_value(
                camera_lat, desired_camera_lat, position_alpha
            )
            camera_lon = PhysicalCameraTrajectory._smooth_longitude(
                camera_lon, desired_camera_lon, position_alpha
            )
            camera_altitude = BaseCamera.smooth_value(
                camera_altitude, desired_altitude, height_alpha
            )
            bearing = BaseCamera.smooth_angle(
                bearing, desired_bearing, bearing_alpha
            )

        target_index = min(index + look_ahead_points, len(samples) - 1)
        target = samples[target_index]
        center_ratio = policy.effective_center_ratio(
            route, runner["canonical_distance"]
        )
        center_index = min(
            index + max(1, int(look_ahead_points * center_ratio)),
            len(samples) - 1,
        )
        center = samples[center_index]
        target_altitude = target["altitude"] + 10.0
        physical_pitch = math.degrees(math.atan2(
            BaseCamera.distance_between(
                (camera_lat, camera_lon, 0.0),
                (target["lat"], target["lon"], 0.0),
            ),
            camera_altitude - target_altitude,
        ))
        frames.append({
            "camera_lat": camera_lat,
            "camera_lon": camera_lon,
            "camera_altitude": camera_altitude,
            "target_lat": target["lat"],
            "target_lon": target["lon"],
            "target_altitude": target_altitude,
            "center_lat": center["lat"],
            "center_lon": center["lon"],
            "center_altitude": center["altitude"],
            "runner_lat": runner["lat"],
            "runner_lon": runner["lon"],
            "runner_altitude": runner["altitude"],
            "bearing": bearing,
            "physical_pitch": physical_pitch,
        })

    sample_distances = [sample["canonical_distance"] for sample in samples]

    return {
        "checkpoint_frames": {
            checkpoint: legacy_frame_at_checkpoint(
                frames, sample_distances, checkpoint
            )
            for checkpoint in checkpoints
        },
    }


def local_context(
    route: RoutePath,
    raw_points: list[tuple[float, float, float]],
    canonical_distances: list[float],
    route_distance_m: float,
):
    index = min(
        max(bisect.bisect_left(canonical_distances, route_distance_m), 1),
        len(raw_points) - 1,
    )
    local_segments = []

    for segment_index in range(max(1, index - 2), min(len(raw_points), index + 3)):
        local_segments.append(
            canonical_distances[segment_index]
            - canonical_distances[segment_index - 1]
        )

    before = route.point_at_distance(max(0.0, route_distance_m - 50.0))
    after = route.point_at_distance(
        min(route.total_distance_m, route_distance_m + 50.0)
    )
    start_end_distance = min(route_distance_m, route.total_distance_m - route_distance_m)
    turn_strength = route.turn_strength_at_distance(route_distance_m, 50.0)
    elevation_change = after.elevation - before.elevation
    labels = []

    if start_end_distance <= 100.0:
        labels.append("route endpoint")
    if turn_strength >= 20.0:
        labels.append("meaningful turn")
    if abs(elevation_change) >= 10.0:
        labels.append("elevation change")
    if local_segments and max(local_segments) >= 20.0:
        labels.append("sparse raw geometry")

    return {
        "distance_m": route_distance_m,
        "percent": 100.0 * route_distance_m / route.total_distance_m,
        "turn_strength": turn_strength,
        "endpoint_distance_m": start_end_distance,
        "local_spacing_m": sum(local_segments) / len(local_segments),
        "local_elevation_change_m": elevation_change,
        "labels": labels or ["no dominant local feature"],
    }


def print_case_summary(policy, frame_count, case, insertion_variance):
    stats = case["stats"]
    print(
        f"{policy.name.upper()} unified {frame_count} frames: "
        f"runtime={case['runtime_seconds']:.3f}s "
        f"pitch={stats['pitch_min']:.3f}..{stats['pitch_max']:.3f}° "
        f"camera-target={stats['camera_target_min']:.3f}..{stats['camera_target_max']:.3f}m "
        f"camera-runner={stats['camera_runner_min']:.3f}..{stats['camera_runner_max']:.3f}m "
        f"max-frame-bearing-change={stats['max_frame_bearing_change']:.3f}° "
        f"pitch>60={stats['pitch_above_60']} "
        f"checkpoint-insertion-camera-delta={insertion_variance:.6f}m"
    )


def print_comparison(title: str, comparison: dict[str, float]):
    print(
        f"{title}: "
        + " ".join(
            f"{name}={value:.3f}"
            for name, value in comparison.items()
        )
    )


def main():
    gpx_path = resolve_gpx_path()
    raw_points = load_raw_gpx(gpx_path)
    route = RoutePath(raw_points)
    canonical_distances = [
        route.distance_at_index(index)
        for index in range(len(raw_points))
    ]
    checkpoints = [
        route.total_distance_m * percentage / 100.0
        for percentage in CHECKPOINT_PERCENTAGES
    ]

    print(f"GPX path: {gpx_path}")
    print(f"Raw GPX points: {len(raw_points)}")
    print(f"Total route distance: {route.total_distance_m:.3f} m")

    for policy in (CHASE_POLICY, WIDE_POLICY):
        unified_cases = {
            frame_count: build_unified_case(
                route, policy, frame_count, checkpoints
            )
            for frame_count in FRAME_COUNTS
        }
        insertion_variances = {
            frame_count: checkpoint_insertion_variance(
                route, policy, frame_count, unified_cases[frame_count]
            )
            for frame_count in FRAME_COUNTS
        }

        for frame_count in FRAME_COUNTS:
            print_case_summary(
                policy,
                frame_count,
                unified_cases[frame_count],
                insertion_variances[frame_count],
            )

        unified_comparisons = {}

        for first_count, second_count in PAIRINGS:
            label = f"{first_count} vs {second_count}"
            comparison, max_checkpoint = pair_comparison(
                unified_cases[first_count],
                unified_cases[second_count],
                checkpoints,
            )
            unified_comparisons[label] = comparison
            print_comparison(
                f"{policy.name.upper()} unified {label}", comparison
            )
            context = local_context(
                route,
                raw_points,
                canonical_distances,
                max_checkpoint,
            )
            print(
                f"  largest camera-position difference at "
                f"{context['distance_m']:.3f}m ({context['percent']:.1f}%): "
                f"turn={context['turn_strength']:.3f}°, "
                f"endpoint-distance={context['endpoint_distance_m']:.3f}m, "
                f"local-spacing={context['local_spacing_m']:.3f}m, "
                f"elevation-change={context['local_elevation_change_m']:.3f}m, "
                f"labels={', '.join(context['labels'])}"
            )

        assert_unified_tolerances(unified_comparisons)

        legacy_cases = {
            frame_count: build_legacy_case(
                route,
                raw_points,
                canonical_distances,
                policy,
                frame_count,
                checkpoints,
            )
            for frame_count in FRAME_COUNTS
        }

        for first_count, second_count in PAIRINGS:
            label = f"{first_count} vs {second_count}"
            comparison, _ = pair_comparison(
                legacy_cases[first_count],
                legacy_cases[second_count],
                checkpoints,
            )
            print_comparison(
                f"{policy.name.upper()} legacy control {label}", comparison
            )

    print("Real-route unified trajectory diagnostic passed.")


if __name__ == "__main__":
    main()
