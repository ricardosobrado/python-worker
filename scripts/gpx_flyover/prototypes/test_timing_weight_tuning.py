#!/usr/bin/env python3
"""Pure-Python curvature-cost tuning sweep for unified camera timing."""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path


PROJECT_DIR = Path(__file__).resolve().parents[1]

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from prototypes.physical_trajectory import (
    CHASE_POLICY,
    PhysicalCameraTrajectory,
    WIDE_POLICY,
)
from prototypes.route_path import RoutePath
from prototypes.test_real_route_trajectory import (
    load_raw_gpx,
    resolve_gpx_path,
)
from prototypes.test_trajectory_continuity import (
    FRAME_COUNT,
    LOCAL_WINDOW_M,
    camera_target_distance,
    curvature_aware_distances,
    dense_distances,
    local_context,
    percentile,
    sample_dense_frames,
    summarize_strategy,
    uniform_distances,
)


WEIGHTS_M_PER_DEGREE = (0.0, 2.5, 5.0, 7.5, 10.0)
POLICIES = {
    "chase": CHASE_POLICY,
    "wide": WIDE_POLICY,
}


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Sweep curvature timing weights for one unified camera mode."
    )
    parser.add_argument(
        "--mode",
        choices=tuple(POLICIES),
        default="chase",
        help="Camera policy to evaluate; default: chase.",
    )
    return parser.parse_args()


def standard_deviation(values):
    mean = sum(values) / len(values)
    return math.sqrt(
        sum((value - mean) ** 2 for value in values) / len(values)
    )


def summarize_weight(weight, distances, frames, route, raw_cumulative):
    summary = summarize_strategy(
        f"weight={weight:g}",
        distances,
        frames,
    )
    route_steps = [
        second - first
        for first, second in zip(distances, distances[1:])
    ]
    pitches = [frame["physical_pitch"] for frame in frames]
    target_distances = [camera_target_distance(frame) for frame in frames]
    worst = summary["largest_view_transition"]
    context = local_context(
        route,
        raw_cumulative,
        worst["previous_distance_m"],
        worst["distance_m"],
        worst["frame"],
    )

    return {
        "weight_m_per_degree": weight,
        "frame_count": len(frames),
        "route_start_m": distances[0],
        "route_end_m": distances[-1],
        "monotonic": all(
            second >= first
            for first, second in zip(distances, distances[1:])
        ),
        "minimum_route_step_m": min(route_steps),
        "maximum_route_step_m": max(route_steps),
        "mean_route_step_m": sum(route_steps) / len(route_steps),
        "p95_route_step_m": percentile(route_steps, 95),
        "route_step_standard_deviation_m": standard_deviation(route_steps),
        "maximum_physical_view_bearing_delta": summary[
            "maximum_view_bearing_delta"
        ],
        "p95_physical_view_bearing_delta": summary[
            "p95_view_bearing_delta"
        ],
        "maximum_trajectory_bearing_delta": summary[
            "maximum_trajectory_bearing_delta"
        ],
        "p95_trajectory_bearing_delta": summary[
            "p95_trajectory_bearing_delta"
        ],
        "maximum_physical_pitch_delta": summary[
            "maximum_physical_pitch_delta"
        ],
        "maximum_camera_position_displacement_m": summary[
            "maximum_camera_displacement"
        ],
        "minimum_physical_pitch": min(pitches),
        "maximum_physical_pitch": max(pitches),
        "minimum_camera_to_target_distance_m": min(target_distances),
        "maximum_camera_to_target_distance_m": max(target_distances),
        "worst_view_jump": {
            "ends_at_distance_m": worst["distance_m"],
            "route_percent": 100.0 * worst["distance_m"] / route.total_distance_m,
            "jump_degrees": worst["view_bearing_delta"],
            "interval_distance_m": (
                worst["distance_m"] - worst["previous_distance_m"]
            ),
            "turn_strength_degrees": context["turn_strength"],
            "interval_turn_strength_degrees": context[
                "interval_turn_strength"
            ],
        },
    }


def report(result):
    worst = result["worst_view_jump"]
    print(
        f"weight={result['weight_m_per_degree']:>4g}: "
        f"steps min/max/mean/p95/std="
        f"{result['minimum_route_step_m']:.3f}/"
        f"{result['maximum_route_step_m']:.3f}/"
        f"{result['mean_route_step_m']:.3f}/"
        f"{result['p95_route_step_m']:.3f}/"
        f"{result['route_step_standard_deviation_m']:.3f}m"
    )
    print(
        "  continuity: "
        f"view max/p95={result['maximum_physical_view_bearing_delta']:.3f}/"
        f"{result['p95_physical_view_bearing_delta']:.3f}° "
        f"trajectory max/p95={result['maximum_trajectory_bearing_delta']:.3f}/"
        f"{result['p95_trajectory_bearing_delta']:.3f}° "
        f"pitch-delta={result['maximum_physical_pitch_delta']:.3f}° "
        f"camera-displacement={result['maximum_camera_position_displacement_m']:.3f}m"
    )
    print(
        "  geometry: "
        f"pitch={result['minimum_physical_pitch']:.3f}.."
        f"{result['maximum_physical_pitch']:.3f}° "
        f"camera-target={result['minimum_camera_to_target_distance_m']:.3f}.."
        f"{result['maximum_camera_to_target_distance_m']:.3f}m"
    )
    print(
        "  worst view jump: "
        f"{worst['jump_degrees']:.3f}° ending at "
        f"{worst['ends_at_distance_m']:.3f}m "
        f"({worst['route_percent']:.1f}%), over "
        f"{worst['interval_distance_m']:.3f}m; "
        f"turn={worst['turn_strength_degrees']:.3f}°, "
        f"interval-turn-max={worst['interval_turn_strength_degrees']:.3f}°"
    )


def main():
    arguments = parse_arguments()
    started_at = time.perf_counter()
    gpx_path = resolve_gpx_path()
    raw_points = load_raw_gpx(gpx_path)
    route = RoutePath(raw_points)
    raw_cumulative = [
        route.distance_at_index(index)
        for index in range(len(raw_points))
    ]
    canonical_distances = dense_distances(route.total_distance_m)
    canonical_frames = PhysicalCameraTrajectory(
        route,
        POLICIES[arguments.mode],
    ).build_frames(canonical_distances)
    results = []

    print(f"Camera mode: {arguments.mode}")

    for weight in WEIGHTS_M_PER_DEGREE:
        if weight == 0.0:
            requested_distances = uniform_distances(route.total_distance_m)
        else:
            requested_distances = curvature_aware_distances(
                canonical_distances,
                canonical_frames,
                weight,
            )

        assert len(requested_distances) == FRAME_COUNT
        assert requested_distances[0] == 0.0
        assert requested_distances[-1] == route.total_distance_m
        assert all(
            second >= first
            for first, second in zip(
                requested_distances,
                requested_distances[1:],
            )
        )

        # The diagnostic samples the canonical 1m reference trajectory, just
        # as v0.4.13 did; it does not render or synthesize extra video frames.
        frames = sample_dense_frames(
            canonical_distances,
            canonical_frames,
            requested_distances,
        )
        result = summarize_weight(
            weight,
            requested_distances,
            frames,
            route,
            raw_cumulative,
        )
        results.append(result)
        report(result)

    print(
        "All weights preserve 60 monotonic samples and exact route endpoints."
    )
    print(
        "Tuning diagnostic passed in "
        f"{time.perf_counter() - started_at:.3f}s."
    )


if __name__ == "__main__":
    main()
