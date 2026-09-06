"""Minimal synthetic routes for cinematic-camera regression coverage.

The routes are expressed as local, meter-based line segments around a neutral
coordinate.  They do not contain geometry copied from uploaded user files and
do not depend on production camera helpers to construct their coordinates.
"""

from __future__ import annotations

from dataclasses import dataclass
import math


_ORIGIN_LATITUDE = 41.1
_ORIGIN_LONGITUDE = -8.6
_METRES_PER_DEGREE = 111_320.0
_FIXTURE_POINT_SPACING_M = 10.0


@dataclass(frozen=True)
class CinematicRouteFixture:
    name: str
    purpose: str
    points: tuple[tuple[float, float, float], ...]
    expected_event_count: int
    expected_event_start_m: float | None = None
    expected_event_peak_m: float | None = None
    expected_event_end_m: float | None = None
    expected_severity_degrees: float | None = None


def _route_from_segments(segments):
    """Build fixed geographic points from bearing/distance/elevation segments."""
    east_m = 0.0
    north_m = 0.0
    elevation_m = 100.0
    points = [(_ORIGIN_LATITUDE, _ORIGIN_LONGITUDE, elevation_m)]
    longitude_scale = _METRES_PER_DEGREE * math.cos(
        math.radians(_ORIGIN_LATITUDE)
    )

    for bearing_degrees, distance_m, elevation_gain_m in segments:
        point_count = max(1, math.ceil(distance_m / _FIXTURE_POINT_SPACING_M))
        step_m = distance_m / point_count
        step_elevation_m = elevation_gain_m / point_count
        bearing_radians = math.radians(bearing_degrees)
        for _ in range(point_count):
            east_m += math.sin(bearing_radians) * step_m
            north_m += math.cos(bearing_radians) * step_m
            elevation_m += step_elevation_m
            points.append((
                _ORIGIN_LATITUDE + north_m / _METRES_PER_DEGREE,
                _ORIGIN_LONGITUDE + east_m / longitude_scale,
                elevation_m,
            ))

    return tuple(points)


SEVERE_FOLD_TIGHT_RETURN = CinematicRouteFixture(
    name="severe_fold_tight_return",
    purpose=(
        "A coincident out-and-back fold that forces camera/target convergence, "
        "a near-180-degree physical-view rotation, and a local route reversal."
    ),
    points=_route_from_segments((
        (0.0, 1_200.0, 18.0),
        (180.0, 1_200.0, -12.0),
        (270.0, 350.0, 4.0),
        (180.0, 500.0, -5.0),
    )),
    expected_event_count=1,
    expected_event_start_m=1236.55,
    expected_event_peak_m=1245.0,
    expected_event_end_m=1249.64,
    expected_severity_degrees=180.0,
)


SEVERE_FOLD_OFFSET_RETURN = CinematicRouteFixture(
    name="severe_fold_offset_return",
    purpose=(
        "A slightly offset oblique return that represents a less symmetric "
        "fold while retaining proximity, strong view rotation, and reversal."
    ),
    points=_route_from_segments((
        (25.0, 1_150.0, 12.0),
        (115.0, 2.0, 0.0),
        (205.0, 1_150.0, -8.0),
        (270.0, 350.0, 2.0),
        (200.0, 500.0, -3.0),
    )),
    expected_event_count=1,
    expected_event_start_m=1188.99,
    expected_event_peak_m=1195.0,
    expected_event_end_m=1199.95,
    expected_severity_degrees=141.59,
)


ORDINARY_GENTLE_CURVE = CinematicRouteFixture(
    name="ordinary_gentle_curve",
    purpose=(
        "A long, progressively curving route with modest elevation change but "
        "without camera/target convergence or a strong local reversal."
    ),
    points=_route_from_segments((
        (0.0, 600.0, 10.0),
        (20.0, 400.0, 5.0),
        (45.0, 500.0, 5.0),
        (70.0, 400.0, -5.0),
        (90.0, 500.0, -5.0),
    )),
    expected_event_count=0,
)


ORDINARY_GRID_TURNS = CinematicRouteFixture(
    name="ordinary_grid_turns",
    purpose=(
        "A multi-turn route with right-angle and diagonal direction changes, "
        "showing that turns alone do not qualify as severe folds."
    ),
    points=_route_from_segments((
        (90.0, 700.0, 0.0),
        (0.0, 500.0, 15.0),
        (270.0, 600.0, -10.0),
        (315.0, 500.0, 0.0),
        (0.0, 500.0, 5.0),
    )),
    expected_event_count=0,
)


SEVERE_FOLD_CINEMATIC_ROUTES = (
    SEVERE_FOLD_TIGHT_RETURN,
    SEVERE_FOLD_OFFSET_RETURN,
)

ORDINARY_CINEMATIC_ROUTES = (
    ORDINARY_GENTLE_CURVE,
    ORDINARY_GRID_TURNS,
)

ALL_CINEMATIC_ROUTES = (
    *SEVERE_FOLD_CINEMATIC_ROUTES,
    *ORDINARY_CINEMATIC_ROUTES,
)
