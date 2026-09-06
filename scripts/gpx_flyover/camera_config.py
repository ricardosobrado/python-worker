"""Project-level camera configuration normalization and validation."""

from dataclasses import dataclass
import math
from types import MappingProxyType
from typing import Any, Mapping

from physical_camera import CHASE_POLICY, WIDE_POLICY
from physical_camera.policies import (
    DEFAULT_CURVATURE_WEIGHT,
    PhysicalCameraPolicy,
)
from physical_camera.cinematic_events import (
    CINEMATIC_EVENTS_OFF,
    FOLD_OVERVIEW_V1,
    VALID_CINEMATIC_EVENT_PROFILES,
)


LEGACY_PIPELINE = "legacy"
PHYSICAL_PIPELINE = "physical"

VALID_PIPELINES = frozenset({
    LEGACY_PIPELINE,
    PHYSICAL_PIPELINE,
})

VALID_CAMERA_MODES = frozenset({
    "chase",
    "wide",
})

VALID_TIMING_MODES = frozenset({
    "uniform",
    "curvature",
})


PHYSICAL_ONLY_OPTIONS = frozenset({
    "timing_mode",
    "curvature_weight",
    "cinematic_events",
})


LEGACY_TUNING_OPTIONS = frozenset({
    "height",
    "distance",
    "look_ahead",
    "position_smoothing",
    "bearing_smoothing",
    "height_smoothing",
    "pitch",
    "center_look_ahead_ratio",
    "minimum_turn_center_look_ahead_ratio",
    "turn_start_degrees",
    "full_turn_degrees",
    "turn_measurement_window",
})


@dataclass(frozen=True)
class CameraConfiguration:
    """Validated configuration for one camera pipeline."""

    pipeline: str
    mode: str
    legacy_options: Mapping[str, Any]
    timing_mode: str | None = None
    curvature_weight: float | None = None
    physical_policy: PhysicalCameraPolicy | None = None
    cinematic_events: str | None = None


def _reject_present_options(
    raw_camera: Mapping[str, Any],
    forbidden_options: frozenset[str],
    pipeline: str,
):
    present = sorted(
        forbidden_options.intersection(raw_camera)
    )

    if present:
        raise ValueError(
            f"Camera pipeline '{pipeline}' does not accept "
            f"option(s): {', '.join(present)}"
        )


def _normalize_curvature_weight(value: Any) -> float:
    if isinstance(value, bool) or not isinstance(
        value,
        (int, float),
    ):
        raise ValueError(
            "camera.curvature_weight must be a finite "
            "non-negative number"
        )

    weight = float(value)

    if not math.isfinite(weight) or weight < 0:
        raise ValueError(
            "camera.curvature_weight must be a finite "
            "non-negative number"
        )

    return weight


def normalize_camera_config(
    raw_camera: Mapping[str, Any] | None,
) -> CameraConfiguration:
    """Normalize project camera options without selecting a renderer."""

    if raw_camera is None:
        raw_camera = {}

    if not isinstance(raw_camera, Mapping):
        raise ValueError("camera options must be an object")

    raw_camera = dict(raw_camera)

    pipeline = raw_camera.get(
        "pipeline",
        LEGACY_PIPELINE,
    )

    if pipeline not in VALID_PIPELINES:
        raise ValueError(
            "camera.pipeline must be one of: legacy, physical"
        )

    mode = raw_camera.get("mode", "chase")

    if mode not in VALID_CAMERA_MODES:
        raise ValueError(
            "camera.mode must be one of: chase, wide"
        )

    if pipeline == LEGACY_PIPELINE:
        _reject_present_options(
            raw_camera,
            PHYSICAL_ONLY_OPTIONS,
            pipeline,
        )

        legacy_options = {
            key: value
            for key, value in raw_camera.items()
            if key != "pipeline"
        }

        return CameraConfiguration(
            pipeline=pipeline,
            mode=mode,
            legacy_options=MappingProxyType(legacy_options),
        )

    unsupported_options = set(raw_camera).difference({
        "pipeline",
        "mode",
        "timing_mode",
        "curvature_weight",
        "cinematic_events",
    })

    if unsupported_options:
        _reject_present_options(
            raw_camera,
            LEGACY_TUNING_OPTIONS,
            pipeline,
        )

        raise ValueError(
            "Camera pipeline 'physical' does not accept "
            "option(s): "
            + ", ".join(sorted(unsupported_options))
        )

    timing_mode = raw_camera.get(
        "timing_mode",
        "curvature",
    )

    if timing_mode not in VALID_TIMING_MODES:
        raise ValueError(
            "camera.timing_mode must be one of: uniform, curvature"
        )

    curvature_weight = _normalize_curvature_weight(
        raw_camera.get(
            "curvature_weight",
            DEFAULT_CURVATURE_WEIGHT,
        )
    )

    physical_policy = (
        CHASE_POLICY
        if mode == "chase"
        else WIDE_POLICY
    )

    cinematic_events = raw_camera.get(
        "cinematic_events",
        CINEMATIC_EVENTS_OFF,
    )

    if cinematic_events not in VALID_CINEMATIC_EVENT_PROFILES:
        raise ValueError(
            "camera.cinematic_events must be one of: off, fold_overview_v1"
        )

    if (
        cinematic_events == FOLD_OVERVIEW_V1.name
        and mode != FOLD_OVERVIEW_V1.camera_mode
    ):
        raise ValueError(
            "camera.cinematic_events 'fold_overview_v1' requires "
            "camera.pipeline 'physical' and camera.mode 'wide'"
        )

    return CameraConfiguration(
        pipeline=pipeline,
        mode=mode,
        legacy_options=MappingProxyType({}),
        timing_mode=timing_mode,
        curvature_weight=curvature_weight,
        physical_policy=physical_policy,
        cinematic_events=cinematic_events,
    )
