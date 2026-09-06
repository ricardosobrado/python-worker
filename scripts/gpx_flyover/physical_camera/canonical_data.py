"""Reusable canonical physical-camera data for timing and event detection."""

from __future__ import annotations

from dataclasses import dataclass
import bisect
import math

from cameras.base import BaseCamera

from .trajectory import PhysicalCameraTrajectory


def _view_bearing(frame: dict) -> float:
    return BaseCamera.bearing_between(
        (frame["camera_lat"], frame["camera_lon"], 0.0),
        (frame["target_lat"], frame["target_lon"], 0.0),
    )


def _target_distance(frame: dict) -> float:
    return BaseCamera.distance_between(
        (frame["camera_lat"], frame["camera_lon"], 0.0),
        (frame["target_lat"], frame["target_lon"], 0.0),
    )


@dataclass(frozen=True)
class CanonicalPhysicalData:
    """One trajectory and its reusable physical measurements."""

    route: object
    policy: object
    step_m: float
    distances: tuple[float, ...]
    frames: tuple[dict, ...]
    target_distances: tuple[float, ...]
    view_bearings: tuple[float, ...]

    def sample_measurements(self, observation_step_m: float):
        """Interpolate detector measurements from this same dense dataset."""
        if observation_step_m <= 0.0 or not math.isfinite(observation_step_m):
            raise ValueError("observation step must be finite and positive")
        count = int(self.route.total_distance_m // observation_step_m)
        requested = [index * observation_step_m for index in range(count + 1)]
        if not math.isclose(requested[-1], self.route.total_distance_m, abs_tol=1e-12):
            requested.append(self.route.total_distance_m)
        separations, bearings = [], []
        for distance_m in requested:
            index = bisect.bisect_right(self.distances, distance_m) - 1
            if index >= len(self.distances) - 1:
                separations.append(self.target_distances[-1])
                bearings.append(self.view_bearings[-1])
                continue
            span = self.distances[index + 1] - self.distances[index]
            amount = 0.0 if span <= 0.0 else (
                distance_m - self.distances[index]
            ) / span
            separations.append(
                self.target_distances[index]
                + amount * (
                    self.target_distances[index + 1]
                    - self.target_distances[index]
                )
            )
            delta = (
                self.view_bearings[index + 1]
                - self.view_bearings[index]
                + 180.0
            ) % 360.0 - 180.0
            bearings.append((self.view_bearings[index] + amount * delta) % 360.0)
        return tuple(requested), tuple(separations), tuple(bearings)


def build_canonical_physical_data(route, policy, step_m: float = 1.0):
    """Build a deterministic route-distance dataset once per camera plan."""
    if step_m <= 0.0 or not math.isfinite(step_m):
        raise ValueError("canonical step must be finite and positive")
    # This is exactly the pre-cinematic production curvature grid. Reusing it
    # preserves ordinary physical output while detector observations are
    # interpolated from the same data at the frozen 5 m spacing.
    count = max(2, int(math.ceil(route.total_distance_m / step_m)) + 1)
    distances = [
        route.total_distance_m * index / (count - 1)
        for index in range(count)
    ]
    frames = PhysicalCameraTrajectory(route, policy).build_frames(distances)
    return CanonicalPhysicalData(
        route=route,
        policy=policy,
        step_m=float(step_m),
        distances=tuple(distances),
        frames=tuple(frames),
        target_distances=tuple(_target_distance(frame) for frame in frames),
        view_bearings=tuple(_view_bearing(frame) for frame in frames),
    )
