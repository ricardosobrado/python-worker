"""Immutable cinematic event schema and versioned production profiles."""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction
import math
from types import MappingProxyType


@dataclass(frozen=True)
class SevereFoldDiagnostics:
    minimum_camera_target_distance_m: float
    minimum_camera_target_distance_at_m: float
    maximum_view_rotation_degrees: float
    maximum_view_rotation_at_m: float
    maximum_view_rotation_degrees_per_m: float
    maximum_route_reversal_degrees: float
    maximum_route_reversal_at_m: float


@dataclass(frozen=True)
class SevereFoldEvent:
    start_distance_m: float
    peak_distance_m: float
    end_distance_m: float
    severity_degrees: float
    diagnostics: SevereFoldDiagnostics

    def __post_init__(self):
        values = (
            self.start_distance_m,
            self.peak_distance_m,
            self.end_distance_m,
            self.severity_degrees,
            *self.diagnostics.__dict__.values(),
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("severe-fold event values must be finite")
        if not self.start_distance_m <= self.peak_distance_m <= self.end_distance_m:
            raise ValueError("event distances must satisfy start <= peak <= end")


@dataclass(frozen=True)
class CanonicalFoldAnalysis:
    sampling_step_m: float
    route_length_m: float
    minimum_camera_target_distance_m: float
    minimum_camera_target_distance_at_m: float
    maximum_view_rotation_degrees: float
    maximum_view_rotation_at_m: float
    maximum_view_rotation_degrees_per_m: float
    strongest_route_reversal_degrees: float
    strongest_route_reversal_at_m: float
    close_candidate_regions: tuple[tuple[float, float], ...]
    events: tuple[SevereFoldEvent, ...]


@dataclass(frozen=True)
class FoldOverviewProfile:
    name: str
    camera_mode: str
    observation_spacing_m: float
    proximity_threshold_m: float
    view_rotation_threshold_degrees: float
    view_rotation_window_m: float
    route_reversal_threshold_degrees: float
    route_reversal_window_m: float
    detector_context_m: float
    prearm_context_m: float
    recovery_context_m: float
    anchor_before_m: float
    anchor_after_m: float
    anchor_sample_step_m: float
    anchor_incoming_window_m: float
    transition_distance_m: float
    enter_duration_s: Fraction
    overview_duration_s: Fraction
    exit_duration_s: Fraction
    altitude_multiplier: float
    rear_distance_multiplier: float


FOLD_OVERVIEW_V1 = FoldOverviewProfile(
    name="fold_overview_v1",
    camera_mode="wide",
    observation_spacing_m=5.0,
    proximity_threshold_m=30.0,
    view_rotation_threshold_degrees=90.0,
    view_rotation_window_m=20.0,
    route_reversal_threshold_degrees=135.0,
    route_reversal_window_m=50.0,
    detector_context_m=75.0,
    prearm_context_m=100.0,
    recovery_context_m=50.0,
    anchor_before_m=100.0,
    anchor_after_m=100.0,
    anchor_sample_step_m=5.0,
    anchor_incoming_window_m=50.0,
    transition_distance_m=150.0,
    enter_duration_s=Fraction(1, 2),
    overview_duration_s=Fraction(1, 3),
    exit_duration_s=Fraction(1, 2),
    altitude_multiplier=1.25,
    rear_distance_multiplier=1.25,
)


CINEMATIC_EVENTS_OFF = "off"
VALID_CINEMATIC_EVENT_PROFILES = MappingProxyType({
    CINEMATIC_EVENTS_OFF: None,
    FOLD_OVERVIEW_V1.name: FOLD_OVERVIEW_V1,
})
