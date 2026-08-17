"""Continuous, distance-addressable route geometry for camera prototypes."""

from __future__ import annotations

import bisect
from dataclasses import dataclass
from typing import Iterable, Sequence

from cameras.base import BaseCamera


@dataclass(frozen=True)
class RoutePoint:
    """A geographic point associated with its cumulative route distance."""

    latitude: float
    longitude: float
    elevation: float
    distance_m: float


class RoutePath:
    """Expose a polyline as a continuous path measured in metres.

    Input points are ``(latitude, longitude, elevation)`` tuples.  Cumulative
    route distances are calculated once during construction; query methods
    thereafter are deterministic and use physical metres rather than indexes.
    """

    _DISTANCE_EPSILON_M = 1e-6

    def __init__(
        self,
        points: Iterable[Sequence[float]],
    ):
        raw_points = [
            (float(point[0]), float(point[1]), float(point[2]))
            for point in points
        ]

        if not raw_points:
            raise ValueError("RoutePath requires at least one route point")

        cumulative_distances = [0.0]

        for previous, current in zip(raw_points, raw_points[1:]):
            cumulative_distances.append(
                cumulative_distances[-1]
                + BaseCamera.distance_between(previous, current)
            )

        self._points = tuple(raw_points)
        self._cumulative_distances = tuple(cumulative_distances)

    @property
    def total_distance_m(self) -> float:
        return self._cumulative_distances[-1]

    def distance_at_index(self, index: int) -> float:
        """Return the cumulative route distance of an original point index."""

        if not 0 <= index < len(self._points):
            raise IndexError("route point index is out of range")

        return self._cumulative_distances[index]

    def point_at_distance(self, distance_m: float) -> RoutePoint:
        """Return an interpolated route point at a clamped route distance."""

        if distance_m <= 0:
            return self._point_from_index(0, 0.0)

        if distance_m >= self.total_distance_m:
            return self._point_from_index(
                len(self._points) - 1,
                self.total_distance_m,
            )

        clamped_distance = float(distance_m)
        lower_index = bisect.bisect_right(
            self._cumulative_distances,
            clamped_distance,
        ) - 1
        upper_index = lower_index + 1

        # Duplicate GPX positions produce zero-length segments.  At a given
        # distance, move forward to the first segment with measurable length.
        while (
            upper_index < len(self._points)
            and self._cumulative_distances[upper_index]
            - self._cumulative_distances[lower_index]
            <= self._DISTANCE_EPSILON_M
        ):
            lower_index = upper_index
            upper_index += 1

        if upper_index >= len(self._points):
            return self._point_from_index(
                len(self._points) - 1,
                self.total_distance_m,
            )

        lower_distance = self._cumulative_distances[lower_index]
        upper_distance = self._cumulative_distances[upper_index]
        fraction = (
            (clamped_distance - lower_distance)
            / (upper_distance - lower_distance)
        )
        lower = self._points[lower_index]
        upper = self._points[upper_index]

        latitude = lower[0] + fraction * (upper[0] - lower[0])
        longitude = self._interpolate_longitude(
            lower[1],
            upper[1],
            fraction,
        )
        elevation = lower[2] + fraction * (upper[2] - lower[2])

        return RoutePoint(
            latitude,
            longitude,
            elevation,
            clamped_distance,
        )

    def bearing_at_distance(
        self,
        distance_m: float,
        window_m: float,
    ) -> float:
        """Return a geographic bearing using a symmetric physical window."""

        if window_m <= 0:
            raise ValueError("window_m must be positive")

        center_distance = min(max(float(distance_m), 0.0), self.total_distance_m)
        start_distance = max(0.0, center_distance - window_m)
        end_distance = min(self.total_distance_m, center_distance + window_m)

        if end_distance - start_distance <= self._DISTANCE_EPSILON_M:
            return 0.0

        return BaseCamera.bearing_between(
            self._as_tuple(self.point_at_distance(start_distance)),
            self._as_tuple(self.point_at_distance(end_distance)),
        )

    def turn_strength_at_distance(
        self,
        distance_m: float,
        window_m: float,
    ) -> float:
        """Return incoming/outgoing bearing delta, or zero at route endpoints."""

        if window_m <= 0:
            raise ValueError("window_m must be positive")

        center_distance = min(max(float(distance_m), 0.0), self.total_distance_m)

        if (
            center_distance - window_m < 0
            or center_distance + window_m > self.total_distance_m
        ):
            return 0.0

        before = self.point_at_distance(center_distance - window_m)
        center = self.point_at_distance(center_distance)
        after = self.point_at_distance(center_distance + window_m)
        incoming = BaseCamera.bearing_between(
            self._as_tuple(before),
            self._as_tuple(center),
        )
        outgoing = BaseCamera.bearing_between(
            self._as_tuple(center),
            self._as_tuple(after),
        )

        return abs(self.shortest_angle_difference(incoming, outgoing))

    @staticmethod
    def shortest_angle_difference(first: float, second: float) -> float:
        return (second - first + 180.0) % 360.0 - 180.0

    def _point_from_index(self, index: int, distance_m: float) -> RoutePoint:
        latitude, longitude, elevation = self._points[index]
        return RoutePoint(latitude, longitude, elevation, distance_m)

    @staticmethod
    def _as_tuple(point: RoutePoint) -> tuple[float, float, float]:
        return point.latitude, point.longitude, point.elevation

    @staticmethod
    def _interpolate_longitude(
        first: float,
        second: float,
        fraction: float,
    ) -> float:
        """Interpolate using the shortest path across the ±180° boundary."""

        delta = (second - first + 180.0) % 360.0 - 180.0
        longitude = first + fraction * delta

        return (longitude + 180.0) % 360.0 - 180.0
