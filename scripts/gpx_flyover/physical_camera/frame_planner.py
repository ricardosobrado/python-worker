"""Production frame budgeting and atomic cinematic-shot planning."""

from __future__ import annotations

import bisect
from dataclasses import asdict, dataclass
from fractions import Fraction
import math

from cameras.base import BaseCamera

from .canonical_data import build_canonical_physical_data
from .cinematic_events import FOLD_OVERVIEW_V1
from .event_detection import analyze_severe_folds
from .timing import curvature_aware_distances, uniform_distances
from .trajectory import PhysicalCameraTrajectory
from .shots.fold_overview import apply_fold_overview_shot, fold_anchor


@dataclass(frozen=True)
class CinematicFoldContext:
    canonical_event: object
    route_length_m: float
    profile: object

    @property
    def event_start_distance_m(self):
        return self.canonical_event.start_distance_m

    @property
    def event_end_distance_m(self):
        return self.canonical_event.end_distance_m

    @property
    def severity_degrees(self):
        return self.canonical_event.severity_degrees

    @property
    def prearm_start_distance_m(self):
        return max(0.0, self.event_start_distance_m - self.profile.prearm_context_m)

    @property
    def recovery_end_distance_m(self):
        return min(
            self.route_length_m,
            self.event_end_distance_m + self.profile.recovery_context_m,
        )


@dataclass(frozen=True)
class FrameBudget:
    enter_frames: int
    overview_frames: int
    exit_frames: int

    @property
    def total_frames(self):
        return self.enter_frames + self.overview_frames + self.exit_frames


@dataclass(frozen=True)
class BudgetFeasibility:
    total_output_frames: int
    requested_cinematic_frames: int
    remaining_normal_frames: int
    cinematic_fraction: float
    minimum_structural_normal_frames: int
    structurally_feasible: bool
    route_distance_before_transition_m: float
    route_distance_after_transition_m: float
    route_distance_outside_event_m: float


@dataclass(frozen=True)
class Allocation:
    distances: tuple[float, ...]
    phases: tuple[str, ...]
    budget: FrameBudget
    progress_strategy: str


@dataclass(frozen=True)
class CinematicPlanResult:
    applied: bool
    runner_distances: tuple[float, ...]
    frames: tuple[dict, ...]
    detected_events: tuple[object, ...]
    applied_events: tuple[object, ...]
    fallback: str | None
    reason: str
    diagnostics: dict
    phase_metadata: tuple[dict, ...]
    detector_analysis: object
    canonical_data: object
    allocation: Allocation | None
    anchor: object | None


def _duration_to_frames(duration, fps):
    raw = Fraction(duration) * fps
    frames = raw.numerator // raw.denominator
    if Fraction(raw.numerator % raw.denominator, raw.denominator) >= Fraction(1, 2):
        frames += 1
    return frames


def _budget(profile, fps):
    counts = tuple(
        _duration_to_frames(duration, fps)
        for duration in (
            profile.enter_duration_s,
            profile.overview_duration_s,
            profile.exit_duration_s,
        )
    )
    if min(counts) < 2:
        raise ValueError("FPS is too low for fold_overview_v1 phase budgets")
    return FrameBudget(*counts)


def _view(frame):
    return BaseCamera.bearing_between(
        (frame["camera_lat"], frame["camera_lon"], 0.0),
        (frame["target_lat"], frame["target_lon"], 0.0),
    )


def _angle_delta(first, second):
    return abs((second - first + 180.0) % 360.0 - 180.0)


class TimingCostProfile:
    def __init__(self, canonical_data, curvature_weight):
        self.distances = canonical_data.distances
        costs = [0.0]
        for index in range(1, len(self.distances)):
            costs.append(
                costs[-1]
                + self.distances[index] - self.distances[index - 1]
                + curvature_weight * _angle_delta(
                    canonical_data.view_bearings[index - 1],
                    canonical_data.view_bearings[index],
                )
            )
        self.costs = tuple(costs)

    def _interpolate(self, requested, x_values, y_values):
        requested = min(max(float(requested), x_values[0]), x_values[-1])
        index = bisect.bisect_right(x_values, requested) - 1
        if index >= len(x_values) - 1:
            return y_values[-1]
        span = x_values[index + 1] - x_values[index]
        if span <= 0.0:
            return y_values[index]
        amount = (requested - x_values[index]) / span
        return y_values[index] + amount * (y_values[index + 1] - y_values[index])

    def cost_at_distance(self, distance_m):
        return self._interpolate(distance_m, self.distances, self.costs)

    def distance_at_cost(self, cost):
        return self._interpolate(cost, self.costs, self.distances)

    def samples(self, start_m, end_m, count, include_start):
        fractions = (
            [index / count for index in range(count)]
            if include_start else
            [(index + 1) / count for index in range(count)]
        )
        start_cost, end_cost = self.cost_at_distance(start_m), self.cost_at_distance(end_m)
        return [
            self.distance_at_cost(start_cost + fraction * (end_cost - start_cost))
            for fraction in fractions
        ]


def _linear_phase(start_m, end_m, count):
    return [
        start_m + index / count * (end_m - start_m)
        for index in range(1, count + 1)
    ]


def _allocate(base_distances, cost_profile, context, frame_count, budget, profile):
    remaining = frame_count - budget.total_frames
    enter_start = context.event_start_distance_m - profile.transition_distance_m
    overview_start = context.event_start_distance_m
    overview_end = context.recovery_end_distance_m
    exit_end = overview_end + profile.transition_distance_m
    pre_cost = cost_profile.cost_at_distance(enter_start) - cost_profile.cost_at_distance(0.0)
    post_cost = cost_profile.cost_at_distance(cost_profile.distances[-1]) - cost_profile.cost_at_distance(exit_end)
    pre_count = round(remaining * pre_cost / max(pre_cost + post_cost, 1e-9))
    pre_count = min(remaining - 1, max(1, pre_count))
    post_count = remaining - pre_count
    pre = cost_profile.samples(0.0, enter_start, pre_count, True)
    enter = _linear_phase(enter_start, overview_start, budget.enter_frames)
    overview = _linear_phase(overview_start, overview_end, budget.overview_frames)
    exit_values = _linear_phase(overview_end, exit_end, budget.exit_frames)
    post = cost_profile.samples(exit_end, cost_profile.distances[-1], post_count, False)
    distances = tuple(pre + enter + overview + exit_values + post)
    phases = tuple(
        ["normal"] * len(pre)
        + ["enter"] * len(enter)
        + ["overview"] * len(overview)
        + ["exit"] * len(exit_values)
        + ["normal"] * len(post)
    )
    if len(distances) != frame_count:
        raise RuntimeError("cinematic allocation changed frame count")
    if not math.isclose(distances[0], 0.0, abs_tol=1e-9):
        raise RuntimeError("cinematic allocation changed route start")
    if not math.isclose(distances[-1], cost_profile.distances[-1], abs_tol=1e-9):
        raise RuntimeError("cinematic allocation changed route end")
    if any(second <= first for first, second in zip(distances, distances[1:])):
        raise RuntimeError("cinematic allocation must be strictly increasing")
    return Allocation(distances, phases, budget, "linear")


def _feasibility(frame_count, budget, route, context, profile):
    remaining = frame_count - budget.total_frames
    before = max(0.0, context.event_start_distance_m - profile.transition_distance_m)
    after_start = min(
        route.total_distance_m,
        context.recovery_end_distance_m + profile.transition_distance_m,
    )
    result = BudgetFeasibility(
        frame_count,
        budget.total_frames,
        remaining,
        budget.total_frames / frame_count,
        2,
        remaining >= 2,
        before,
        max(0.0, route.total_distance_m - after_start),
        before + max(0.0, route.total_distance_m - after_start),
    )
    if frame_count < budget.total_frames:
        return result, "insufficient_total_frames"
    if remaining < 2:
        return result, "insufficient_normal_frames"
    if context.event_start_distance_m < profile.transition_distance_m:
        return result, "insufficient_entry_distance"
    if route.total_distance_m - context.recovery_end_distance_m < profile.transition_distance_m:
        return result, "insufficient_exit_distance"
    return result, None


def _event_regions(events):
    return [
        {
            "start_distance_m": event.start_distance_m,
            "peak_distance_m": event.peak_distance_m,
            "end_distance_m": event.end_distance_m,
            "severity_degrees": event.severity_degrees,
            "diagnostics": asdict(event.diagnostics),
        }
        for event in events
    ]


def _diagnostics(profile, events, applied_events, fallback, reason, feasibility, allocation):
    phases = allocation.phases if allocation else ()
    distances = allocation.distances if allocation else ()
    normal_steps = [
        distances[index] - distances[index - 1]
        for index in range(1, len(distances))
        if phases[index - 1] == phases[index] == "normal"
    ]
    return {
        "profile": profile.name,
        "events_detected": len(events),
        "events_applied": len(applied_events),
        "fallback": fallback,
        "fallback_reason": reason if fallback else None,
        "event_regions": _event_regions(events),
        "reserved_frames": {
            phase: phases.count(phase)
            for phase in ("enter", "overview", "exit")
        },
        "cinematic_fraction": feasibility.cinematic_fraction if feasibility else 0.0,
        "minimum_normal_frames": feasibility.minimum_structural_normal_frames if feasibility else 2,
        "maximum_normal_route_step": max(normal_steps, default=0.0),
    }


def _fallback(reason, route, canonical, analysis, distances, frames, profile, feasibility=None):
    events = analysis.events if analysis is not None else ()
    diagnostics = _diagnostics(
        profile, events, (), "current_physical", reason, feasibility, None
    )
    return CinematicPlanResult(
        False,
        tuple(distances),
        tuple(frames),
        tuple(events),
        (),
        "current_physical",
        reason,
        diagnostics,
        tuple({"phase": "normal", "weight": 0.0} for _ in frames),
        analysis,
        canonical,
        None,
        None,
    )


def build_cinematic_plan(
    route,
    policy,
    frame_count,
    fps,
    timing_mode,
    curvature_weight,
    profile=FOLD_OVERVIEW_V1,
    *,
    detector_analysis=None,
):
    """Build an opt-in plan from one shared canonical physical dataset."""
    canonical = build_canonical_physical_data(route, policy)
    if timing_mode == "uniform":
        current_distances = uniform_distances(route.total_distance_m, frame_count)
    elif timing_mode == "curvature":
        current_distances = curvature_aware_distances(
            canonical.distances,
            canonical.frames,
            frame_count,
            curvature_weight,
        )
    else:
        raise ValueError(f"Unsupported physical timing mode: {timing_mode}")
    current_frames = PhysicalCameraTrajectory(route, policy).build_frames(current_distances)
    if policy.name != profile.camera_mode:
        return _fallback(
            "camera_mode_not_supported", route, canonical, None,
            current_distances, current_frames, profile,
        )
    analysis = detector_analysis or analyze_severe_folds(canonical, profile)
    if not analysis.events:
        return _fallback(
            "no_detected_event", route, canonical, analysis,
            current_distances, current_frames, profile,
        )
    contexts = tuple(
        CinematicFoldContext(event, route.total_distance_m, profile)
        for event in analysis.events
    )
    if len(contexts) != 1:
        regions = [
            (
                max(0.0, item.event_start_distance_m - profile.transition_distance_m),
                min(route.total_distance_m, item.recovery_end_distance_m + profile.transition_distance_m),
            )
            for item in contexts
        ]
        overlaps = any(second[0] <= first[1] for first, second in zip(regions, regions[1:]))
        reason = "overlapping_event_budget" if overlaps else "multiple_event_budget_unsupported"
        return _fallback(
            reason, route, canonical, analysis,
            current_distances, current_frames, profile,
        )

    budget = _budget(profile, fps)
    feasibility, failure = _feasibility(frame_count, budget, route, contexts[0], profile)
    if failure:
        return _fallback(
            failure, route, canonical, analysis,
            current_distances, current_frames, profile, feasibility,
        )
    try:
        cost_profile = TimingCostProfile(canonical, curvature_weight)
        allocation = _allocate(
            current_distances,
            cost_profile,
            contexts[0],
            frame_count,
            budget,
            profile,
        )
        normal_frames = PhysicalCameraTrajectory(route, policy).build_frames(allocation.distances)
        frames, metadata = apply_fold_overview_shot(
            route,
            policy,
            allocation.distances,
            normal_frames,
            contexts,
            profile,
            geometry_reference=(current_distances, current_frames),
        )
        numeric_fields = (
            "camera_lat", "camera_lon", "camera_altitude",
            "target_lat", "target_lon", "target_altitude",
            "runner_lat", "runner_lon", "runner_altitude", "physical_pitch",
        )
        if any(
            not math.isfinite(frame[field])
            for frame in frames for field in numeric_fields
        ):
            raise ValueError("non-finite cinematic geometry")
        if any(not 0.0 < frame["physical_pitch"] < 90.0 for frame in frames):
            raise ValueError("invalid cinematic pitch")
    except (ValueError, RuntimeError, OverflowError):
        return _fallback(
            "invalid_geometry", route, canonical, analysis,
            current_distances, current_frames, profile, feasibility,
        )

    diagnostics = _diagnostics(
        profile, analysis.events, analysis.events, None, "applied", feasibility, allocation
    )
    return CinematicPlanResult(
        True,
        allocation.distances,
        tuple(frames),
        tuple(analysis.events),
        tuple(analysis.events),
        None,
        "applied",
        diagnostics,
        tuple(metadata),
        analysis,
        canonical,
        allocation,
        fold_anchor(route, contexts[0], profile),
    )
