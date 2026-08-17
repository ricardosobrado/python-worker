"""Unified physical camera trajectory prototype.

This module deliberately composes RoutePath and the distance-aware smoothing
helpers without changing the production camera classes.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable

from cameras.base import BaseCamera
from prototypes.distance_smoothing import (
    response_alpha,
    smooth_angle,
    smooth_value,
)
from prototypes.route_path import RoutePath, RoutePoint


TARGET_ALTITUDE_OFFSET_M = 10.0


@dataclass(frozen=True)
class PhysicalCameraPolicy:
    """Physical geometry and response-length configuration for one camera."""

    name: str
    height_m: float
    rear_offset_m: float
    look_ahead_m: float
    position_response_m: float
    bearing_response_m: float
    height_response_m: float
    center_ratio: float | None = None
    straight_center_ratio: float | None = None
    minimum_turn_center_ratio: float | None = None
    turn_start_degrees: float = 20.0
    full_turn_degrees: float = 90.0
    turn_window_m: float = 50.0
    direction_window_m: float = 50.0

    def effective_center_ratio(
        self,
        route: RoutePath,
        runner_distance_m: float,
    ) -> float:
        """Return fixed Chase or turn-aware Wide center composition."""

        if self.center_ratio is not None:
            return self.center_ratio

        if (
            self.straight_center_ratio is None
            or self.minimum_turn_center_ratio is None
        ):
            raise ValueError("camera policy does not define a center ratio")

        turn_strength = route.turn_strength_at_distance(
            runner_distance_m,
            self.turn_window_m,
        )

        if turn_strength <= self.turn_start_degrees:
            return self.straight_center_ratio

        if turn_strength >= self.full_turn_degrees:
            return self.minimum_turn_center_ratio

        progress = (
            (turn_strength - self.turn_start_degrees)
            / (self.full_turn_degrees - self.turn_start_degrees)
        )

        return (
            self.straight_center_ratio
            + progress
            * (
                self.minimum_turn_center_ratio
                - self.straight_center_ratio
            )
        )


CHASE_POLICY = PhysicalCameraPolicy(
    name="chase",
    height_m=230.0,
    rear_offset_m=150.0,
    look_ahead_m=75.0,
    center_ratio=0.65,
    position_response_m=94.9,
    bearing_response_m=119.9,
    height_response_m=94.9,
)

WIDE_POLICY = PhysicalCameraPolicy(
    name="wide",
    height_m=480.0,
    rear_offset_m=280.0,
    look_ahead_m=150.0,
    straight_center_ratio=0.80,
    minimum_turn_center_ratio=0.55,
    turn_start_degrees=20.0,
    full_turn_degrees=90.0,
    turn_window_m=50.0,
    position_response_m=119.9,
    bearing_response_m=161.6,
    height_response_m=119.9,
)


class PhysicalCameraTrajectory:
    """Build CameraFrame-compatible physical frames along a RoutePath.

    Advancing is intentionally sequential and monotonic.  Each requested
    runner interval is internally integrated in small route-distance steps,
    making the trajectory independent of the caller's output frame spacing.
    """

    def __init__(
        self,
        route: RoutePath,
        policy: PhysicalCameraPolicy,
        integration_step_m: float = 1.0,
    ):
        if integration_step_m <= 0:
            raise ValueError("integration_step_m must be positive")

        self.route = route
        self.policy = policy
        self.integration_step_m = float(integration_step_m)
        self.reset()

    def reset(self) -> None:
        """Discard smoothing state before beginning a new trajectory."""

        self._previous_runner_distance_m: float | None = None
        self._camera_lat: float | None = None
        self._camera_lon: float | None = None
        self._camera_altitude: float | None = None
        self._bearing: float | None = None

    def build_frames(
        self,
        runner_distances_m: Iterable[float],
    ) -> list[dict[str, float]]:
        self.reset()

        return [
            self.advance_to(runner_distance_m)
            for runner_distance_m in runner_distances_m
        ]

    def advance_to(
        self,
        runner_distance_m: float,
    ) -> dict[str, float]:
        """Advance monotonically and return a frame at a route distance."""

        runner_distance_m = min(
            max(float(runner_distance_m), 0.0),
            self.route.total_distance_m,
        )

        if self._previous_runner_distance_m is None:
            self._initialize_at(runner_distance_m)
        else:
            if runner_distance_m < self._previous_runner_distance_m:
                raise ValueError("runner distances must be monotonic")

            self._integrate_to(runner_distance_m)

        return self._build_frame(runner_distance_m)

    def _initialize_at(self, runner_distance_m: float) -> None:
        desired = self._desired_camera_state(runner_distance_m)
        self._camera_lat = desired["latitude"]
        self._camera_lon = desired["longitude"]
        self._camera_altitude = desired["altitude"]
        self._bearing = desired["bearing"]
        self._previous_runner_distance_m = runner_distance_m

    def _integrate_to(self, runner_distance_m: float) -> None:
        assert self._previous_runner_distance_m is not None

        distance_to_advance = (
            runner_distance_m - self._previous_runner_distance_m
        )
        step_count = max(
            1,
            math.ceil(distance_to_advance / self.integration_step_m),
        )
        route_step_m = distance_to_advance / step_count
        start_distance_m = self._previous_runner_distance_m

        for step_index in range(1, step_count + 1):
            step_distance_m = start_distance_m + route_step_m * step_index
            desired = self._desired_camera_state(step_distance_m)
            self._smooth_to(desired, route_step_m)

        self._previous_runner_distance_m = runner_distance_m

    def _desired_camera_state(
        self,
        runner_distance_m: float,
    ) -> dict[str, float]:
        runner = self.route.point_at_distance(runner_distance_m)
        bearing = self.route.bearing_at_distance(
            runner_distance_m,
            self.policy.direction_window_m,
        )
        camera_latitude, camera_longitude = BaseCamera.offset_point(
            runner.latitude,
            runner.longitude,
            (bearing + 180.0) % 360.0,
            self.policy.rear_offset_m,
        )

        return {
            "latitude": camera_latitude,
            "longitude": camera_longitude,
            "altitude": runner.elevation + self.policy.height_m,
            "bearing": bearing,
        }

    def _smooth_to(
        self,
        desired: dict[str, float],
        route_step_m: float,
    ) -> None:
        assert self._camera_lat is not None
        assert self._camera_lon is not None
        assert self._camera_altitude is not None
        assert self._bearing is not None

        position_alpha = response_alpha(
            route_step_m,
            self.policy.position_response_m,
        )
        altitude_alpha = response_alpha(
            route_step_m,
            self.policy.height_response_m,
        )
        bearing_alpha = response_alpha(
            route_step_m,
            self.policy.bearing_response_m,
        )

        self._camera_lat = smooth_value(
            self._camera_lat,
            desired["latitude"],
            position_alpha,
        )
        self._camera_lon = self._smooth_longitude(
            self._camera_lon,
            desired["longitude"],
            position_alpha,
        )
        self._camera_altitude = smooth_value(
            self._camera_altitude,
            desired["altitude"],
            altitude_alpha,
        )
        self._bearing = smooth_angle(
            self._bearing,
            desired["bearing"],
            bearing_alpha,
        )

    def _build_frame(
        self,
        runner_distance_m: float,
    ) -> dict[str, float]:
        assert self._camera_lat is not None
        assert self._camera_lon is not None
        assert self._camera_altitude is not None
        assert self._bearing is not None

        runner = self.route.point_at_distance(runner_distance_m)
        target = self.route.point_at_distance(
            runner_distance_m + self.policy.look_ahead_m
        )
        center_ratio = self.policy.effective_center_ratio(
            self.route,
            runner_distance_m,
        )
        center = self.route.point_at_distance(
            runner_distance_m + self.policy.look_ahead_m * center_ratio
        )
        target_altitude = target.elevation + TARGET_ALTITUDE_OFFSET_M
        horizontal_distance_m = BaseCamera.distance_between(
            (self._camera_lat, self._camera_lon, 0.0),
            (target.latitude, target.longitude, 0.0),
        )
        vertical_drop_m = self._camera_altitude - target_altitude
        physical_pitch = math.degrees(
            math.atan2(horizontal_distance_m, vertical_drop_m)
        )

        return {
            "camera_lat": self._camera_lat,
            "camera_lon": self._camera_lon,
            "camera_altitude": self._camera_altitude,
            "target_lat": target.latitude,
            "target_lon": target.longitude,
            "target_altitude": target_altitude,
            "center_lat": center.latitude,
            "center_lon": center.longitude,
            "center_altitude": center.elevation,
            "runner_lat": runner.latitude,
            "runner_lon": runner.longitude,
            "runner_altitude": runner.elevation,
            "bearing": self._bearing,
            "physical_pitch": physical_pitch,
        }

    @staticmethod
    def _smooth_longitude(
        previous: float,
        current: float,
        alpha: float,
    ) -> float:
        delta = (current - previous + 180.0) % 360.0 - 180.0
        longitude = previous + alpha * delta

        return (longitude + 180.0) % 360.0 - 180.0
