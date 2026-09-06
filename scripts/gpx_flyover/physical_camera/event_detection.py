"""Output-independent canonical severe-fold detection."""

from __future__ import annotations

from .cinematic_events import (
    CanonicalFoldAnalysis,
    FOLD_OVERVIEW_V1,
    SevereFoldDiagnostics,
    SevereFoldEvent,
)


def shortest_angular_distance_degrees(first: float, second: float) -> float:
    return abs((second - first + 180.0) % 360.0 - 180.0)


def _nearest_index(distances, requested):
    if requested <= distances[0]:
        return 0
    if requested >= distances[-1]:
        return len(distances) - 1
    low, high = 0, len(distances) - 1
    while low + 1 < high:
        middle = (low + high) // 2
        if distances[middle] < requested:
            low = middle
        else:
            high = middle
    return low if requested - distances[low] <= distances[high] - requested else high


def _fixed_window_view_rotation(distances, bearings, center_m, window_m):
    half = window_m / 2.0
    if center_m - half < distances[0] or center_m + half > distances[-1]:
        return None
    first = _nearest_index(distances, center_m - half)
    second = _nearest_index(distances, center_m + half)
    span = distances[second] - distances[first]
    if span <= 0.0:
        return None
    rotation = shortest_angular_distance_degrees(bearings[first], bearings[second])
    return rotation, rotation / span


def _true_regions(states):
    result, start = [], None
    for index, state in enumerate(list(states) + [False]):
        if state and start is None:
            start = index
        elif not state and start is not None:
            result.append((start, index - 1))
            start = None
    return result


def _interpolate_threshold(distance_a, value_a, distance_b, value_b, threshold):
    if distance_b <= distance_a or value_a == value_b:
        return distance_b
    fraction = (threshold - value_a) / (value_b - value_a)
    return distance_a + min(1.0, max(0.0, fraction)) * (distance_b - distance_a)


def _physical_region_bounds(distances, separations, first, last, threshold):
    start, end = distances[first], distances[last]
    if first > 0:
        start = _interpolate_threshold(
            distances[first - 1], separations[first - 1],
            distances[first], separations[first], threshold,
        )
    if last + 1 < len(distances):
        end = _interpolate_threshold(
            distances[last], separations[last],
            distances[last + 1], separations[last + 1], threshold,
        )
    return start, end


def analyze_severe_folds(canonical_data, profile=FOLD_OVERVIEW_V1):
    """Detect events using canonical route data only—never output timing."""
    if canonical_data.policy.name != profile.camera_mode:
        raise ValueError(
            f"{profile.name} detection requires camera mode {profile.camera_mode!r}"
        )
    distances, separations, bearings = canonical_data.sample_measurements(
        profile.observation_spacing_m
    )
    route = canonical_data.route
    minimum_index = min(range(len(distances)), key=separations.__getitem__)

    view_signals, reversals = [], []
    for index, distance_m in enumerate(distances):
        signal = _fixed_window_view_rotation(
            distances, bearings, distance_m, profile.view_rotation_window_m
        )
        if signal is not None:
            view_signals.append((signal[0], signal[1], index))
        reversals.append((
            route.turn_strength_at_distance(
                distance_m, profile.route_reversal_window_m
            ),
            index,
        ))
    maximum_view = max(view_signals, default=(0.0, 0.0, 0))
    strongest_reversal = max(reversals, default=(0.0, 0))

    close_regions = _true_regions(
        value < profile.proximity_threshold_m for value in separations
    )
    physical_regions, events = [], []
    for first, last in close_regions:
        start_m, end_m = _physical_region_bounds(
            distances, separations, first, last, profile.proximity_threshold_m
        )
        physical_regions.append((start_m, end_m))
        context_start = max(0.0, start_m - profile.detector_context_m)
        context_end = min(route.total_distance_m, end_m + profile.detector_context_m)
        context_indexes = [
            index for index, distance_m in enumerate(distances)
            if context_start <= distance_m <= context_end
        ]
        local_view = max(
            (signal for signal in view_signals if signal[2] in context_indexes),
            default=(0.0, 0.0, first),
        )
        local_reversal = max(
            (signal for signal in reversals if signal[1] in context_indexes),
            default=(0.0, first),
        )
        if (
            local_view[0] < profile.view_rotation_threshold_degrees
            or local_reversal[0] < profile.route_reversal_threshold_degrees
        ):
            continue
        peak_index = min(range(first, last + 1), key=separations.__getitem__)
        diagnostics = SevereFoldDiagnostics(
            separations[peak_index],
            distances[peak_index],
            local_view[0],
            distances[local_view[2]],
            local_view[1],
            local_reversal[0],
            distances[local_reversal[1]],
        )
        events.append(SevereFoldEvent(
            start_m,
            distances[peak_index],
            end_m,
            local_view[0],
            diagnostics,
        ))

    return CanonicalFoldAnalysis(
        profile.observation_spacing_m,
        route.total_distance_m,
        separations[minimum_index],
        distances[minimum_index],
        maximum_view[0],
        distances[maximum_view[2]],
        maximum_view[1],
        strongest_reversal[0],
        distances[strongest_reversal[1]],
        tuple(physical_regions),
        tuple(events),
    )
