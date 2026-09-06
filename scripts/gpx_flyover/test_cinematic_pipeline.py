#!/usr/bin/env python3
"""Production regression coverage for opt-in fold_overview_v1."""

from __future__ import annotations

from dataclasses import FrozenInstanceError, replace
from functools import lru_cache
import hashlib
import inspect
import math
from pathlib import Path

from cameras import create_camera
from cameras.base import BaseCamera
from camera_config import normalize_camera_config
from physical_camera import (
    CHASE_POLICY,
    FOLD_OVERVIEW_V1,
    PhysicalCameraTrajectory,
    RoutePath,
    WIDE_POLICY,
    build_cinematic_plan,
)
from physical_camera.cinematic_events import SevereFoldDiagnostics, SevereFoldEvent
from physical_camera.cinematic_events import VALID_CINEMATIC_EVENT_PROFILES
from physical_camera.frame_planner import _budget
from prototypes.diagnose_canonical_cinematic_integration import build_plan as prototype_plan
from task import build_physical_camera_frames, load_gpx_points, resample_points


# Declared before the formal comparison. The 2 degree event tolerance covers
# interpolation of 5 m detector observations from the shared <1 m dataset.
PARITY = {
    "event_distance_m": 0.25,
    "event_severity_degrees": 2.0,
    "reserved_distance_m": 0.25,
    "anchor_horizontal_m": 0.25,
    "anchor_elevation_m": 0.05,
    "overview_bearing_degrees": 0.25,
    "camera_horizontal_m": 0.25,
    "target_horizontal_m": 0.25,
    "altitude_m": 0.05,
    "bearing_degrees": 0.25,
    "pitch_degrees": 0.25,
}


@lru_cache(maxsize=1)
def uploaded_routes():
    project = Path(__file__).resolve().parent
    roots = (Path("/data") / "uploads", project.parents[1] / "data" / "uploads")
    records, seen = [], set()
    for root in roots:
        for path in sorted(root.glob("*/*.gpx")):
            digest = hashlib.sha256(path.read_bytes()).digest()
            if digest in seen:
                continue
            seen.add(digest)
            records.append((str(path), tuple(load_gpx_points(path))))
    if len(records) < 4:
        raise RuntimeError("production cinematic regression requires four unique uploaded GPX routes")
    return tuple(records)


def horizontal(first, second):
    return BaseCamera.distance_between(
        (first[0], first[1], 0.0),
        (second[0], second[1], 0.0),
    )


def view(frame):
    return BaseCamera.bearing_between(
        (frame["camera_lat"], frame["camera_lon"], 0.0),
        (frame["target_lat"], frame["target_lon"], 0.0),
    )


def angle(first, second):
    return abs((second - first + 180.0) % 360.0 - 180.0)


def production_plan(points, frame_count=60, fps=12):
    return build_cinematic_plan(
        RoutePath(points), WIDE_POLICY, frame_count, fps, "curvature", 5.0
    )


@lru_cache(maxsize=None)
def cached_plan(route_index, frame_count=60, fps=12):
    return production_plan(uploaded_routes()[route_index][1], frame_count, fps)


def detected_route_indexes():
    return tuple(
        index for index in range(len(uploaded_routes()))
        if cached_plan(index).detected_events
    )


def no_event_route_indexes():
    return tuple(
        index for index in range(len(uploaded_routes()))
        if not cached_plan(index).detected_events
    )


def test_profile_and_detector_contract():
    assert FOLD_OVERVIEW_V1.name == "fold_overview_v1"
    assert FOLD_OVERVIEW_V1.observation_spacing_m == 5.0
    assert FOLD_OVERVIEW_V1.transition_distance_m == 150.0
    assert FOLD_OVERVIEW_V1.altitude_multiplier == 1.25
    try:
        FOLD_OVERVIEW_V1.transition_distance_m = 151.0
    except FrozenInstanceError:
        pass
    else:
        raise AssertionError("fold_overview_v1 is mutable")
    try:
        VALID_CINEMATIC_EVENT_PROFILES["other"] = FOLD_OVERVIEW_V1
    except TypeError:
        pass
    else:
        raise AssertionError("cinematic profile registry is mutable")
    signature = inspect.signature(__import__(
        "physical_camera.event_detection", fromlist=["analyze_severe_folds"]
    ).analyze_severe_folds)
    assert not {"fps", "duration", "frame_count", "runner_distances"}.intersection(signature.parameters)


def test_prototype_parity():
    indexes = detected_route_indexes()
    assert len(indexes) == 2
    for route_index in indexes:
        points = uploaded_routes()[route_index][1]
        production = cached_plan(route_index)
        _, route, prototype, _ = prototype_plan(points, "wide")
        assert production.applied and prototype.applied
        actual, expected = production.detected_events[0], prototype.shot_contexts[0].canonical_event
        for field in ("start_distance_m", "peak_distance_m", "end_distance_m"):
            assert abs(getattr(actual, field) - getattr(expected, field)) <= PARITY["event_distance_m"]
        assert abs(actual.severity_degrees - expected.severity_degrees) <= PARITY["event_severity_degrees"]
        assert max(abs(a - b) for a, b in zip(
            production.runner_distances, prototype.allocation.distances
        )) <= PARITY["reserved_distance_m"]
        assert horizontal(
            (production.anchor.latitude, production.anchor.longitude),
            (prototype.anchor.latitude, prototype.anchor.longitude),
        ) <= PARITY["anchor_horizontal_m"]
        assert abs(production.anchor.elevation - prototype.anchor.elevation) <= PARITY["anchor_elevation_m"]
        prod_overview = next(item for item in production.phase_metadata if item["phase"] == "overview")
        proto_overview = next(item for item in prototype.metadata if item["phase"] == "overview")
        assert angle(prod_overview["overview_view_bearing"], proto_overview["overview_view_bearing"]) <= PARITY["overview_bearing_degrees"]
        for actual_frame, expected_frame in zip(production.frames, prototype.frames):
            assert horizontal(
                (actual_frame["camera_lat"], actual_frame["camera_lon"]),
                (expected_frame["camera_lat"], expected_frame["camera_lon"]),
            ) <= PARITY["camera_horizontal_m"]
            assert horizontal(
                (actual_frame["target_lat"], actual_frame["target_lon"]),
                (expected_frame["target_lat"], expected_frame["target_lon"]),
            ) <= PARITY["target_horizontal_m"]
            for field in ("camera_altitude", "target_altitude"):
                assert abs(actual_frame[field] - expected_frame[field]) <= PARITY["altitude_m"]
            assert angle(view(actual_frame), view(expected_frame)) <= PARITY["bearing_degrees"]
            assert abs(actual_frame["physical_pitch"] - expected_frame["physical_pitch"]) <= PARITY["pitch_degrees"]
        assert production.runner_distances[0] == 0.0
        assert production.runner_distances[-1] == route.total_distance_m
        assert all(b > a for a, b in zip(production.runner_distances, production.runner_distances[1:]))
        assert all(math.isfinite(value) for frame in production.frames for value in frame.values())


def test_default_pipeline_identity():
    for _, points in uploaded_routes():
        omitted = normalize_camera_config({"pipeline": "physical", "mode": "wide"})
        explicit_off = normalize_camera_config({
            "pipeline": "physical", "mode": "wide", "cinematic_events": "off"
        })
        assert build_physical_camera_frames(points, 60, omitted) == build_physical_camera_frames(points, 60, explicit_off)
        chase = normalize_camera_config({"pipeline": "physical", "mode": "chase"})
        first = build_physical_camera_frames(points, 60, chase)
        second = build_physical_camera_frames(points, 60, chase)
        assert first == second
        sampled = resample_points(points, 60)
        for mode in ("chase", "wide"):
            implicit_config = normalize_camera_config({"mode": mode})
            explicit_config = normalize_camera_config({"pipeline": "legacy", "mode": mode})
            implicit = create_camera(
                implicit_config.mode, dict(implicit_config.legacy_options)
            ).build_path(sampled)
            explicit = create_camera(
                explicit_config.mode, dict(explicit_config.legacy_options)
            ).build_path(sampled)
            assert implicit == explicit


def test_no_event_and_chase_identity():
    indexes = no_event_route_indexes()
    assert len(indexes) >= 2
    for route_index in indexes:
        points = uploaded_routes()[route_index][1]
        plan = cached_plan(route_index)
        reference = build_physical_camera_frames(
            points, 60, normalize_camera_config({"pipeline": "physical", "mode": "wide"})
        )
        assert not plan.applied and plan.reason == "no_detected_event"
        assert (list(plan.runner_distances), list(plan.frames)) == reference
    for _, points in uploaded_routes():
        route = RoutePath(points)
        plan = build_cinematic_plan(route, CHASE_POLICY, 60, 12, "curvature", 5.0)
        reference = build_physical_camera_frames(
            points, 60, normalize_camera_config({"pipeline": "physical", "mode": "chase"})
        )
        assert not plan.applied and plan.reason == "camera_mode_not_supported"
        assert (list(plan.runner_distances), list(plan.frames)) == reference


def test_fps_duration_detector_identity_and_budgets():
    route_index = detected_route_indexes()[0]
    points = uploaded_routes()[route_index][1]
    reference_event = cached_plan(route_index).detected_events
    cases = ((3, 12), (5, 12), (5, 24), (5, 30), (10, 12), (15, 12), (15, 30))
    for duration, fps in cases:
        plan = production_plan(points, duration * fps, fps)
        assert plan.detected_events == reference_event
    assert (_budget(FOLD_OVERVIEW_V1, 12).enter_frames, _budget(FOLD_OVERVIEW_V1, 12).overview_frames, _budget(FOLD_OVERVIEW_V1, 12).exit_frames) == (6, 4, 6)
    assert (_budget(FOLD_OVERVIEW_V1, 24).enter_frames, _budget(FOLD_OVERVIEW_V1, 24).overview_frames, _budget(FOLD_OVERVIEW_V1, 24).exit_frames) == (12, 8, 12)
    assert (_budget(FOLD_OVERVIEW_V1, 30).enter_frames, _budget(FOLD_OVERVIEW_V1, 30).overview_frames, _budget(FOLD_OVERVIEW_V1, 30).exit_frames) == (15, 10, 15)


def test_atomic_and_multiple_event_fallback_and_metadata():
    route_index = detected_route_indexes()[0]
    points = uploaded_routes()[route_index][1]
    normal = cached_plan(route_index)
    duplicate_analysis = replace(
        normal.detector_analysis,
        events=(normal.detected_events[0], normal.detected_events[0]),
    )
    fallback = build_cinematic_plan(
        RoutePath(points), WIDE_POLICY, 60, 12, "curvature", 5.0,
        detector_analysis=duplicate_analysis,
    )
    reference = build_physical_camera_frames(
        points, 60, normalize_camera_config({"pipeline": "physical", "mode": "wide"})
    )
    assert not fallback.applied
    assert fallback.reason == "overlapping_event_budget"
    assert (list(fallback.runner_distances), list(fallback.frames)) == reference
    required = {
        "profile", "events_detected", "events_applied", "fallback",
        "fallback_reason", "event_regions", "reserved_frames",
        "cinematic_fraction", "minimum_normal_frames",
        "maximum_normal_route_step",
    }
    assert required == set(normal.diagnostics)
    assert normal.diagnostics["profile"] == "fold_overview_v1"
    assert normal.diagnostics["events_detected"] == 1
    assert normal.diagnostics["events_applied"] == 1
    assert normal.diagnostics["reserved_frames"] == {"enter": 6, "overview": 4, "exit": 6}

    route = RoutePath([(52.0, 21.0, 100.0), (52.001, 21.0, 100.0)])
    diagnostic = SevereFoldDiagnostics(1.0, 50.0, 150.0, 50.0, 7.5, 170.0, 50.0)
    event = SevereFoldEvent(50.0, 55.0, 60.0, 150.0, diagnostic)
    base = production_plan(points).detector_analysis
    too_early = replace(base, route_length_m=route.total_distance_m, events=(event,))
    short_plan = build_cinematic_plan(
        route, WIDE_POLICY, 60, 12, "curvature", 5.0,
        detector_analysis=too_early,
    )
    assert not short_plan.applied and short_plan.reason == "insufficient_entry_distance"
    assert all(item["phase"] == "normal" for item in short_plan.phase_metadata)


def main():
    test_profile_and_detector_contract()
    test_prototype_parity()
    test_default_pipeline_identity()
    test_no_event_and_chase_identity()
    test_fps_duration_detector_identity_and_budgets()
    test_atomic_and_multiple_event_fallback_and_metadata()
    print("Production cinematic pipeline tests passed.")


if __name__ == "__main__":
    main()
