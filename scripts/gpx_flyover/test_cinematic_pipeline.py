#!/usr/bin/env python3
"""Self-contained production regression coverage for fold_overview_v1."""

from __future__ import annotations

from dataclasses import FrozenInstanceError, replace
from functools import lru_cache
from fractions import Fraction
import inspect
import math

from cameras import create_camera
from camera_config import normalize_camera_config
from physical_camera import (
    CHASE_POLICY,
    FOLD_OVERVIEW_V1,
    PhysicalCameraTrajectory,
    RoutePath,
    WIDE_POLICY,
    build_cinematic_plan,
)
from physical_camera.cinematic_events import (
    SevereFoldDiagnostics,
    SevereFoldEvent,
    VALID_CINEMATIC_EVENT_PROFILES,
)
from physical_camera.frame_planner import _budget
from task import build_physical_camera_frames, resample_points
from test_fixtures import (
    ALL_CINEMATIC_ROUTES,
    ORDINARY_CINEMATIC_ROUTES,
    SEVERE_FOLD_CINEMATIC_ROUTES,
)


EVENT_DISTANCE_TOLERANCE_M = 1.0
EVENT_SEVERITY_TOLERANCE_DEGREES = 2.0


def production_plan(fixture, frame_count=60, fps=12):
    return build_cinematic_plan(
        RoutePath(fixture.points),
        WIDE_POLICY,
        frame_count,
        fps,
        "curvature",
        5.0,
    )


@lru_cache(maxsize=None)
def cached_plan(fixture, frame_count=60, fps=12):
    return production_plan(fixture, frame_count, fps)


def assert_close(actual, expected, tolerance, label):
    assert abs(actual - expected) <= tolerance, (
        f"{label}: expected {expected:.3f} +/- {tolerance:.3f}, "
        f"got {actual:.3f}"
    )


def assert_valid_frame_geometry(frames):
    numeric_fields = (
        "camera_lat",
        "camera_lon",
        "camera_altitude",
        "target_lat",
        "target_lon",
        "target_altitude",
        "center_lat",
        "center_lon",
        "center_altitude",
        "runner_lat",
        "runner_lon",
        "runner_altitude",
        "bearing",
        "physical_pitch",
    )
    for frame in frames:
        assert all(math.isfinite(frame[field]) for field in numeric_fields)
        assert -90.0 <= frame["camera_lat"] <= 90.0
        assert -180.0 <= frame["camera_lon"] <= 180.0
        assert -90.0 <= frame["target_lat"] <= 90.0
        assert -180.0 <= frame["target_lon"] <= 180.0
        assert 0.0 < frame["physical_pitch"] < 90.0


def test_fixture_contract():
    assert tuple(
        fixture.name for fixture in SEVERE_FOLD_CINEMATIC_ROUTES
    ) == (
        "severe_fold_tight_return",
        "severe_fold_offset_return",
    )
    assert tuple(
        fixture.name for fixture in ORDINARY_CINEMATIC_ROUTES
    ) == (
        "ordinary_gentle_curve",
        "ordinary_grid_turns",
    )
    assert len(ALL_CINEMATIC_ROUTES) == 4
    assert all(fixture.points for fixture in ALL_CINEMATIC_ROUTES)


def test_profile_and_detector_contract():
    assert FOLD_OVERVIEW_V1.name == "fold_overview_v1"
    assert FOLD_OVERVIEW_V1.camera_mode == "wide"
    assert FOLD_OVERVIEW_V1.observation_spacing_m == 5.0
    assert FOLD_OVERVIEW_V1.proximity_threshold_m == 30.0
    assert FOLD_OVERVIEW_V1.view_rotation_threshold_degrees == 90.0
    assert FOLD_OVERVIEW_V1.view_rotation_window_m == 20.0
    assert FOLD_OVERVIEW_V1.route_reversal_threshold_degrees == 135.0
    assert FOLD_OVERVIEW_V1.route_reversal_window_m == 50.0
    assert FOLD_OVERVIEW_V1.detector_context_m == 75.0
    assert FOLD_OVERVIEW_V1.transition_distance_m == 150.0
    assert FOLD_OVERVIEW_V1.enter_duration_s == Fraction(1, 2)
    assert FOLD_OVERVIEW_V1.overview_duration_s == Fraction(1, 3)
    assert FOLD_OVERVIEW_V1.exit_duration_s == Fraction(1, 2)
    assert FOLD_OVERVIEW_V1.altitude_multiplier == 1.25
    assert FOLD_OVERVIEW_V1.rear_distance_multiplier == 1.25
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
    assert not {
        "fps", "duration", "frame_count", "runner_distances"
    }.intersection(signature.parameters)


def test_severe_fold_golden_detection_and_planning():
    for fixture in SEVERE_FOLD_CINEMATIC_ROUTES:
        plan = cached_plan(fixture)
        assert len(plan.detected_events) == fixture.expected_event_count == 1
        assert plan.applied and plan.reason == "applied"
        assert plan.fallback is None
        event = plan.detected_events[0]
        assert_close(
            event.start_distance_m,
            fixture.expected_event_start_m,
            EVENT_DISTANCE_TOLERANCE_M,
            f"{fixture.name} event start",
        )
        assert_close(
            event.peak_distance_m,
            fixture.expected_event_peak_m,
            EVENT_DISTANCE_TOLERANCE_M,
            f"{fixture.name} event peak",
        )
        assert_close(
            event.end_distance_m,
            fixture.expected_event_end_m,
            EVENT_DISTANCE_TOLERANCE_M,
            f"{fixture.name} event end",
        )
        assert_close(
            event.severity_degrees,
            fixture.expected_severity_degrees,
            EVENT_SEVERITY_TOLERANCE_DEGREES,
            f"{fixture.name} event severity",
        )
        assert event.diagnostics.minimum_camera_target_distance_m < 30.0
        assert event.diagnostics.maximum_view_rotation_degrees >= 90.0
        assert event.diagnostics.maximum_route_reversal_degrees >= 135.0
        assert len(plan.frames) == len(plan.runner_distances) == 60
        assert plan.runner_distances[0] == 0.0
        assert math.isclose(
            plan.runner_distances[-1],
            plan.canonical_data.route.total_distance_m,
            abs_tol=1e-9,
        )
        assert all(
            second > first
            for first, second in zip(
                plan.runner_distances, plan.runner_distances[1:]
            )
        )
        assert plan.diagnostics["reserved_frames"] == {
            "enter": 6,
            "overview": 4,
            "exit": 6,
        }
        assert_valid_frame_geometry(plan.frames)


def test_cinematic_geometry_and_normal_frame_identity():
    for fixture in SEVERE_FOLD_CINEMATIC_ROUTES:
        plan = cached_plan(fixture)
        ordinary_frames = PhysicalCameraTrajectory(
            RoutePath(fixture.points), WIDE_POLICY
        ).build_frames(plan.runner_distances)
        changed_active_frame = False
        for frame, ordinary, metadata in zip(
            plan.frames, ordinary_frames, plan.phase_metadata
        ):
            if metadata["phase"] == "normal":
                assert frame == ordinary
            elif frame != ordinary:
                changed_active_frame = True
        assert changed_active_frame
        assert plan.anchor is not None
        assert all(math.isfinite(value) for value in (
            plan.anchor.latitude,
            plan.anchor.longitude,
            plan.anchor.elevation,
            plan.anchor.incoming_bearing,
        ))


def test_default_pipeline_identity():
    for fixture in ALL_CINEMATIC_ROUTES:
        points = fixture.points
        omitted = normalize_camera_config({
            "pipeline": "physical", "mode": "wide"
        })
        explicit_off = normalize_camera_config({
            "pipeline": "physical",
            "mode": "wide",
            "cinematic_events": "off",
        })
        assert build_physical_camera_frames(
            points, 60, omitted
        ) == build_physical_camera_frames(points, 60, explicit_off)

        chase = normalize_camera_config({
            "pipeline": "physical", "mode": "chase"
        })
        first = build_physical_camera_frames(points, 60, chase)
        second = build_physical_camera_frames(points, 60, chase)
        assert first == second

        sampled = resample_points(points, 60)
        for mode in ("chase", "wide"):
            implicit_config = normalize_camera_config({"mode": mode})
            explicit_config = normalize_camera_config({
                "pipeline": "legacy", "mode": mode
            })
            implicit = create_camera(
                implicit_config.mode, dict(implicit_config.legacy_options)
            ).build_path(sampled)
            explicit = create_camera(
                explicit_config.mode, dict(explicit_config.legacy_options)
            ).build_path(sampled)
            assert implicit == explicit


def test_ordinary_no_event_and_chase_identity():
    for fixture in ORDINARY_CINEMATIC_ROUTES:
        points = fixture.points
        plan = cached_plan(fixture)
        reference = build_physical_camera_frames(
            points,
            60,
            normalize_camera_config({"pipeline": "physical", "mode": "wide"}),
        )
        assert fixture.expected_event_count == 0
        assert not plan.detected_events
        assert not plan.applied and plan.reason == "no_detected_event"
        assert plan.fallback == "current_physical"
        assert (list(plan.runner_distances), list(plan.frames)) == reference
        assert all(item["phase"] == "normal" for item in plan.phase_metadata)

    for fixture in ALL_CINEMATIC_ROUTES:
        points = fixture.points
        route = RoutePath(points)
        plan = build_cinematic_plan(
            route, CHASE_POLICY, 60, 12, "curvature", 5.0
        )
        reference = build_physical_camera_frames(
            points,
            60,
            normalize_camera_config({"pipeline": "physical", "mode": "chase"}),
        )
        assert not plan.applied and plan.reason == "camera_mode_not_supported"
        assert plan.fallback == "current_physical"
        assert (list(plan.runner_distances), list(plan.frames)) == reference


def test_fps_duration_detector_identity_and_budgets():
    cases = ((3, 12), (5, 12), (5, 24), (5, 30), (10, 12), (15, 12), (15, 30))
    for fixture in SEVERE_FOLD_CINEMATIC_ROUTES:
        reference_event = cached_plan(fixture).detected_events
        for duration, fps in cases:
            plan = production_plan(fixture, duration * fps, fps)
            assert plan.detected_events == reference_event
    assert (
        _budget(FOLD_OVERVIEW_V1, 12).enter_frames,
        _budget(FOLD_OVERVIEW_V1, 12).overview_frames,
        _budget(FOLD_OVERVIEW_V1, 12).exit_frames,
    ) == (6, 4, 6)
    assert (
        _budget(FOLD_OVERVIEW_V1, 24).enter_frames,
        _budget(FOLD_OVERVIEW_V1, 24).overview_frames,
        _budget(FOLD_OVERVIEW_V1, 24).exit_frames,
    ) == (12, 8, 12)
    assert (
        _budget(FOLD_OVERVIEW_V1, 30).enter_frames,
        _budget(FOLD_OVERVIEW_V1, 30).overview_frames,
        _budget(FOLD_OVERVIEW_V1, 30).exit_frames,
    ) == (15, 10, 15)


def test_atomic_and_multiple_event_fallback_and_metadata():
    fixture = SEVERE_FOLD_CINEMATIC_ROUTES[0]
    points = fixture.points
    normal = cached_plan(fixture)
    duplicate_analysis = replace(
        normal.detector_analysis,
        events=(normal.detected_events[0], normal.detected_events[0]),
    )
    fallback = build_cinematic_plan(
        RoutePath(points),
        WIDE_POLICY,
        60,
        12,
        "curvature",
        5.0,
        detector_analysis=duplicate_analysis,
    )
    reference = build_physical_camera_frames(
        points,
        60,
        normalize_camera_config({"pipeline": "physical", "mode": "wide"}),
    )
    assert not fallback.applied
    assert fallback.reason == "overlapping_event_budget"
    assert (list(fallback.runner_distances), list(fallback.frames)) == reference

    required = {
        "profile",
        "events_detected",
        "events_applied",
        "fallback",
        "fallback_reason",
        "event_regions",
        "reserved_frames",
        "cinematic_fraction",
        "minimum_normal_frames",
        "maximum_normal_route_step",
    }
    assert required == set(normal.diagnostics)
    assert normal.diagnostics["profile"] == "fold_overview_v1"
    assert normal.diagnostics["events_detected"] == 1
    assert normal.diagnostics["events_applied"] == 1

    short_route = RoutePath([
        (52.0, 21.0, 100.0),
        (52.001, 21.0, 100.0),
    ])
    diagnostic = SevereFoldDiagnostics(
        1.0, 50.0, 150.0, 50.0, 7.5, 170.0, 50.0
    )
    event = SevereFoldEvent(50.0, 55.0, 60.0, 150.0, diagnostic)
    too_early = replace(
        normal.detector_analysis,
        route_length_m=short_route.total_distance_m,
        events=(event,),
    )
    short_plan = build_cinematic_plan(
        short_route,
        WIDE_POLICY,
        60,
        12,
        "curvature",
        5.0,
        detector_analysis=too_early,
    )
    assert not short_plan.applied
    assert short_plan.reason == "insufficient_entry_distance"
    assert all(item["phase"] == "normal" for item in short_plan.phase_metadata)


def main():
    test_fixture_contract()
    test_profile_and_detector_contract()
    test_severe_fold_golden_detection_and_planning()
    test_cinematic_geometry_and_normal_frame_identity()
    test_default_pipeline_identity()
    test_ordinary_no_event_and_chase_identity()
    test_fps_duration_detector_identity_and_budgets()
    test_atomic_and_multiple_event_fallback_and_metadata()
    print("Production cinematic pipeline tests passed.")


if __name__ == "__main__":
    main()
