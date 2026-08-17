import math
import sys
from dataclasses import dataclass
from pathlib import Path


PROJECT_DIR = Path(__file__).resolve().parents[1]

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from cameras.base import BaseCamera
from prototypes.distance_smoothing import (
    response_alpha,
    smooth_angle,
    smooth_value,
)


SPACINGS_METERS = (10, 25, 50, 100)
CHECKPOINTS_METERS = (400, 800, 1100, 1400, 1800)
TOTAL_ROUTE_DISTANCE_METERS = 2000
TARGET_LOOK_AHEAD_METERS = 150
TARGET_ALTITUDE_OFFSET_METERS = 10
DISTANCE_AWARE_INTEGRATION_STEP_METERS = 1

TOLERANCES = {
    "position_lag": 15,
    "camera_to_target_distance": 20,
    "bearing": 3,
    "physical_pitch": 1.5,
    "camera_altitude": 5,
}


CAMERAS = {
    "chase": {
        "camera_height": 110,
        "camera_distance": 175,
        "position_response_m": 94.9,
        "bearing_response_m": 119.9,
        "height_response_m": 94.9,
        "legacy_position_alpha": 0.10,
        "legacy_bearing_alpha": 0.08,
        "legacy_height_alpha": 0.10,
    },
    "wide": {
        "camera_height": 220,
        "camera_distance": 400,
        "position_response_m": 119.9,
        "bearing_response_m": 161.6,
        "height_response_m": 119.9,
        "legacy_position_alpha": 0.08,
        "legacy_bearing_alpha": 0.06,
        "legacy_height_alpha": 0.08,
    },
}


@dataclass(frozen=True)
class RoutePoint:
    distance: float
    latitude: float
    longitude: float
    elevation: float


def heading_at(distance: float) -> float:
    if distance < 600:
        return 0.0

    if distance < 900:
        return (distance - 600) * 30 / 300

    if distance < 1200:
        return 30.0

    return 120.0


def build_dense_route():
    latitude = 41.1
    longitude = -8.6
    route = [RoutePoint(0, latitude, longitude, 100.0)]

    for distance in range(1, TOTAL_ROUTE_DISTANCE_METERS + 1):
        latitude, longitude = BaseCamera.offset_point(
            latitude,
            longitude,
            heading_at(distance - 0.5),
            1,
        )

        elevation = (
            100.0
            + 0.012 * distance
            + 4.0 * math.sin(distance / 180)
        )

        route.append(
            RoutePoint(
                distance,
                latitude,
                longitude,
                elevation,
            )
        )

    return route


DENSE_ROUTE = build_dense_route()


def point_at_distance(distance: float) -> RoutePoint:
    clamped_distance = min(
        max(distance, 0),
        TOTAL_ROUTE_DISTANCE_METERS,
    )

    lower_index = int(math.floor(clamped_distance))
    upper_index = min(
        lower_index + 1,
        TOTAL_ROUTE_DISTANCE_METERS,
    )
    fraction = clamped_distance - lower_index
    lower = DENSE_ROUTE[lower_index]
    upper = DENSE_ROUTE[upper_index]

    return RoutePoint(
        clamped_distance,
        lower.latitude + fraction * (upper.latitude - lower.latitude),
        lower.longitude + fraction * (upper.longitude - lower.longitude),
        lower.elevation + fraction * (upper.elevation - lower.elevation),
    )


def route_samples(spacing: int):
    distances = list(range(0, TOTAL_ROUTE_DISTANCE_METERS, spacing))

    if distances[-1] != TOTAL_ROUTE_DISTANCE_METERS:
        distances.append(TOTAL_ROUTE_DISTANCE_METERS)

    return [point_at_distance(distance) for distance in distances]


def shortest_angle_difference(first: float, second: float) -> float:
    return (second - first + 180) % 360 - 180


def route_distance(first: RoutePoint, second: RoutePoint) -> float:
    return BaseCamera.distance_between(
        (first.latitude, first.longitude, first.elevation),
        (second.latitude, second.longitude, second.elevation),
    )


def build_frames(camera_name: str, spacing: int, distance_aware: bool):
    config = CAMERAS[camera_name]
    samples = route_samples(spacing)
    frames = {}
    previous_runner = None
    smoothed_latitude = None
    smoothed_longitude = None
    smoothed_altitude = None
    smoothed_bearing = None

    for index, runner in enumerate(samples):
        if previous_runner is None:
            step_distance = 0.0
        else:
            step_distance = route_distance(previous_runner, runner)

        integration_steps = 1

        if distance_aware and step_distance > 0:
            integration_steps = math.ceil(
                step_distance
                / DISTANCE_AWARE_INTEGRATION_STEP_METERS
            )

        for integration_index in range(1, integration_steps + 1):
            if previous_runner is None:
                integration_runner = runner
                integration_distance = 0.0
            else:
                progress = integration_index / integration_steps
                integration_runner = point_at_distance(
                    previous_runner.distance
                    + progress
                    * (runner.distance - previous_runner.distance)
                )
                integration_distance = (
                    step_distance / integration_steps
                )

            travel_bearing = heading_at(
                integration_runner.distance
            )
            desired_latitude, desired_longitude = (
                BaseCamera.offset_point(
                    integration_runner.latitude,
                    integration_runner.longitude,
                    (travel_bearing + 180) % 360,
                    config["camera_distance"],
                )
            )
            desired_altitude = (
                integration_runner.elevation
                + config["camera_height"]
            )

            if distance_aware:
                position_alpha = response_alpha(
                    integration_distance,
                    config["position_response_m"],
                )
                bearing_alpha = response_alpha(
                    integration_distance,
                    config["bearing_response_m"],
                )
                height_alpha = response_alpha(
                    integration_distance,
                    config["height_response_m"],
                )
            else:
                position_alpha = config["legacy_position_alpha"]
                bearing_alpha = config["legacy_bearing_alpha"]
                height_alpha = config["legacy_height_alpha"]

            smoothed_latitude = smooth_value(
                smoothed_latitude,
                desired_latitude,
                position_alpha,
            )
            smoothed_longitude = smooth_value(
                smoothed_longitude,
                desired_longitude,
                position_alpha,
            )
            smoothed_altitude = smooth_value(
                smoothed_altitude,
                desired_altitude,
                height_alpha,
            )
            smoothed_bearing = smooth_angle(
                smoothed_bearing,
                travel_bearing,
                bearing_alpha,
            )

        desired_camera = RoutePoint(
            runner.distance,
            desired_latitude,
            desired_longitude,
            desired_altitude,
        )
        camera = RoutePoint(
            runner.distance,
            smoothed_latitude,
            smoothed_longitude,
            smoothed_altitude,
        )
        target = point_at_distance(
            runner.distance + TARGET_LOOK_AHEAD_METERS
        )

        horizontal_distance = route_distance(camera, target)
        vertical_difference = (
            camera.elevation
            - (target.elevation + TARGET_ALTITUDE_OFFSET_METERS)
        )
        physical_pitch = math.degrees(
            math.atan2(horizontal_distance, vertical_difference)
        )

        frames[round(runner.distance)] = {
            "position_lag": route_distance(camera, desired_camera),
            "camera_to_target_distance": horizontal_distance,
            "bearing": smoothed_bearing,
            "camera_altitude": camera.elevation,
            "physical_pitch": physical_pitch,
        }

        previous_runner = runner

    return {
        checkpoint: frames[checkpoint]
        for checkpoint in CHECKPOINTS_METERS
    }


def metric_variance(results_by_spacing, metric):
    maximum = 0.0

    for checkpoint in CHECKPOINTS_METERS:
        values = [
            results_by_spacing[spacing][checkpoint][metric]
            for spacing in SPACINGS_METERS
        ]

        if metric == "bearing":
            variance = max(
                abs(shortest_angle_difference(first, second))
                for first in values
                for second in values
            )
        else:
            variance = max(values) - min(values)

        maximum = max(maximum, variance)

    return maximum


def assert_tolerances(results_by_spacing):
    variances = {
        metric: metric_variance(results_by_spacing, metric)
        for metric in TOLERANCES
    }

    for metric, tolerance in TOLERANCES.items():
        assert variances[metric] <= tolerance, (
            f"{metric} variance {variances[metric]:.3f} exceeds "
            f"tolerance {tolerance:.3f}"
        )

    return variances


def report(camera_name, model_name, results_by_spacing, variances):
    print(f"{camera_name.upper()} {model_name}")

    for spacing in SPACINGS_METERS:
        last_checkpoint = CHECKPOINTS_METERS[-1]
        metrics = results_by_spacing[spacing][last_checkpoint]

        print(
            f"  spacing={spacing:>3}m"
            f" lag={metrics['position_lag']:.3f}m"
            f" camera_target={metrics['camera_to_target_distance']:.3f}m"
            f" bearing={metrics['bearing']:.3f}deg"
            f" altitude={metrics['camera_altitude']:.3f}m"
            f" pitch={metrics['physical_pitch']:.3f}deg"
        )

    print(
        "  maximum_variance"
        + " ".join(
            f"{metric}={value:.3f}"
            for metric, value in variances.items()
        )
    )


def main():
    for camera_name in CAMERAS:
        distance_aware_results = {
            spacing: build_frames(camera_name, spacing, True)
            for spacing in SPACINGS_METERS
        }

        distance_aware_variances = assert_tolerances(
            distance_aware_results
        )

        report(
            camera_name,
            "DISTANCE_AWARE",
            distance_aware_results,
            distance_aware_variances,
        )

        legacy_results = {
            spacing: build_frames(camera_name, spacing, False)
            for spacing in SPACINGS_METERS
        }

        legacy_variances = {
            metric: metric_variance(legacy_results, metric)
            for metric in TOLERANCES
        }

        report(
            camera_name,
            "LEGACY_CONTROL",
            legacy_results,
            legacy_variances,
        )

    print("Distance-aware smoothing prototype passed.")


if __name__ == "__main__":
    main()
