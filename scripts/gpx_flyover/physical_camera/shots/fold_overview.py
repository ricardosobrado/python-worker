"""Frozen fold_overview_v1 geometry and transition behavior."""

from __future__ import annotations

from dataclasses import dataclass
import math

from cameras.base import BaseCamera

from ..policies import TARGET_ALTITUDE_OFFSET_M


@dataclass(frozen=True)
class FoldAnchor:
    latitude: float
    longitude: float
    elevation: float
    context_start_distance_m: float
    context_end_distance_m: float
    incoming_bearing: float


def _signed_delta(first, second):
    return (second - first + 180.0) % 360.0 - 180.0


def _smoothstep(value):
    value = min(1.0, max(0.0, value))
    return value * value * (3.0 - 2.0 * value)


def _interpolate(first, second, amount):
    return first + (second - first) * amount


def _interpolate_longitude(first, second, amount):
    return (first + _signed_delta(first, second) * amount + 180.0) % 360.0 - 180.0


def _interpolate_angle(first, second, amount):
    return (first + _signed_delta(first, second) * amount) % 360.0


def _sample_distances(start, end, step_m):
    distances, distance = [], start
    while distance < end:
        distances.append(distance)
        distance += step_m
    distances.append(end)
    return distances


def fold_anchor(route, context, profile):
    start = max(0.0, context.event_start_distance_m - profile.anchor_before_m)
    end = min(route.total_distance_m, context.event_end_distance_m + profile.anchor_after_m)
    points = [
        route.point_at_distance(distance)
        for distance in _sample_distances(start, end, profile.anchor_sample_step_m)
    ]
    latitude = sum(point.latitude for point in points) / len(points)
    elevation = sum(point.elevation for point in points) / len(points)
    sin_lon = sum(math.sin(math.radians(point.longitude)) for point in points)
    cos_lon = sum(math.cos(math.radians(point.longitude)) for point in points)
    longitude = math.degrees(math.atan2(sin_lon, cos_lon))
    incoming_start = max(0.0, context.event_start_distance_m - profile.anchor_incoming_window_m)
    incoming_a = route.point_at_distance(incoming_start)
    incoming_b = route.point_at_distance(context.event_start_distance_m)
    incoming_bearing = BaseCamera.bearing_between(
        (incoming_a.latitude, incoming_a.longitude, incoming_a.elevation),
        (incoming_b.latitude, incoming_b.longitude, incoming_b.elevation),
    )
    return FoldAnchor(latitude, longitude, elevation, start, end, incoming_bearing)


def _event_weight(distance_m, context, transition_distance_m):
    enter_start = max(0.0, context.event_start_distance_m - transition_distance_m)
    exit_end = context.recovery_end_distance_m + transition_distance_m
    if distance_m < enter_start or distance_m > exit_end:
        return 0.0, "normal"
    if distance_m < context.event_start_distance_m:
        progress = (distance_m - enter_start) / max(
            context.event_start_distance_m - enter_start, 1e-9
        )
        return _smoothstep(progress), "enter"
    if distance_m <= context.recovery_end_distance_m:
        return 1.0, "overview"
    progress = (distance_m - context.recovery_end_distance_m) / transition_distance_m
    return 1.0 - _smoothstep(progress), "exit"


def apply_fold_overview_shot(
    route,
    policy,
    distances,
    frames,
    contexts,
    profile,
    *,
    geometry_reference,
):
    reference_distances, reference_frames = geometry_reference
    anchors = {context: fold_anchor(route, context, profile) for context in contexts}
    overview_bearings = {}
    for context, anchor in anchors.items():
        before = max(
            (index for index, distance in enumerate(reference_distances)
             if distance <= anchor.context_start_distance_m),
            default=0,
        )
        after = next(
            (index for index, distance in enumerate(reference_distances)
             if distance >= anchor.context_end_distance_m),
            len(reference_frames) - 1,
        )
        before_view = BaseCamera.bearing_between(
            (reference_frames[before]["camera_lat"], reference_frames[before]["camera_lon"], 0.0),
            (reference_frames[before]["target_lat"], reference_frames[before]["target_lon"], 0.0),
        )
        after_view = BaseCamera.bearing_between(
            (reference_frames[after]["camera_lat"], reference_frames[after]["camera_lon"], 0.0),
            (reference_frames[after]["target_lat"], reference_frames[after]["target_lon"], 0.0),
        )
        overview_bearings[context] = _interpolate_angle(before_view, after_view, 0.5)

    output, metadata = [], []
    for distance_m, frame in zip(distances, frames):
        candidates = []
        for context in contexts:
            weight, phase = _event_weight(distance_m, context, profile.transition_distance_m)
            if weight > 0.0:
                candidates.append((weight, context, phase))
        if not candidates:
            output.append(dict(frame))
            metadata.append({"phase": "normal", "weight": 0.0})
            continue

        weight, context, phase = max(candidates, key=lambda item: item[0])
        anchor = anchors[context]
        overview_bearing = overview_bearings[context]
        camera_lat, camera_lon = BaseCamera.offset_point(
            anchor.latitude,
            anchor.longitude,
            (overview_bearing + 180.0) % 360.0,
            policy.rear_offset_m * profile.rear_distance_multiplier,
        )
        camera_altitude = anchor.elevation + policy.height_m * profile.altitude_multiplier
        target_altitude = anchor.elevation + TARGET_ALTITUDE_OFFSET_M
        altered = dict(frame)
        altered.update({
            "camera_lat": _interpolate(frame["camera_lat"], camera_lat, weight),
            "camera_lon": _interpolate_longitude(frame["camera_lon"], camera_lon, weight),
            "camera_altitude": _interpolate(frame["camera_altitude"], camera_altitude, weight),
            "target_lat": _interpolate(frame["target_lat"], anchor.latitude, weight),
            "target_lon": _interpolate_longitude(frame["target_lon"], anchor.longitude, weight),
            "target_altitude": _interpolate(frame["target_altitude"], target_altitude, weight),
            "center_lat": _interpolate(frame["center_lat"], anchor.latitude, weight),
            "center_lon": _interpolate_longitude(frame["center_lon"], anchor.longitude, weight),
            "center_altitude": _interpolate(frame["center_altitude"], anchor.elevation, weight),
        })
        horizontal = BaseCamera.distance_between(
            (altered["camera_lat"], altered["camera_lon"], 0.0),
            (altered["target_lat"], altered["target_lon"], 0.0),
        )
        vertical = altered["camera_altitude"] - altered["target_altitude"]
        altered["physical_pitch"] = math.degrees(math.atan2(horizontal, vertical))
        output.append(altered)
        metadata.append({
            "phase": phase,
            "weight": weight,
            "overview_view_bearing": overview_bearing,
            "fold_camera_lat": camera_lat,
            "fold_camera_lon": camera_lon,
            "fold_camera_altitude": camera_altitude,
        })
    return output, metadata
