"""Deterministic project-level camera configuration tests."""

from camera_config import (
    LEGACY_PIPELINE,
    PHYSICAL_PIPELINE,
    CameraConfiguration,
    normalize_camera_config,
)
from physical_camera import CHASE_POLICY, WIDE_POLICY
from physical_camera.policies import DEFAULT_CURVATURE_WEIGHT


def assert_raises_value_error(raw_camera, message):
    try:
        normalize_camera_config(raw_camera)
    except ValueError as error:
        assert message in str(error), str(error)
    else:
        raise AssertionError("Expected ValueError")


def test_defaults_and_legacy_preservation():
    default = normalize_camera_config({})
    assert isinstance(default, CameraConfiguration)
    assert default.pipeline == LEGACY_PIPELINE
    assert default.mode == "chase"
    assert dict(default.legacy_options) == {}
    assert default.timing_mode is None
    assert default.curvature_weight is None
    assert default.physical_policy is None

    legacy_options = {
        "mode": "wide",
        "height": 225,
        "distance": 405,
        "look_ahead": 255,
        "position_smoothing": 0.08,
        "bearing_smoothing": 0.06,
        "height_smoothing": 0.08,
        "pitch": 55,
        "center_look_ahead_ratio": 0.80,
    }
    configured = normalize_camera_config(legacy_options)
    assert configured.pipeline == LEGACY_PIPELINE
    assert configured.mode == "wide"
    assert dict(configured.legacy_options) == legacy_options

    explicit = normalize_camera_config({
        "pipeline": "legacy",
        "mode": "chase",
    })
    assert explicit.pipeline == LEGACY_PIPELINE
    assert dict(explicit.legacy_options) == {"mode": "chase"}


def test_pipeline_and_mode_validation():
    assert normalize_camera_config({"pipeline": "physical"}).pipeline == PHYSICAL_PIPELINE
    assert normalize_camera_config({"mode": "chase"}).mode == "chase"
    assert normalize_camera_config({"mode": "wide"}).mode == "wide"
    assert_raises_value_error({"pipeline": "other"}, "camera.pipeline")
    assert_raises_value_error({"mode": "orbit"}, "camera.mode")


def test_physical_defaults_and_policies():
    chase = normalize_camera_config({"pipeline": "physical"})
    assert chase.mode == "chase"
    assert chase.timing_mode == "curvature"
    assert chase.curvature_weight == DEFAULT_CURVATURE_WEIGHT
    assert chase.physical_policy is CHASE_POLICY
    assert dict(chase.legacy_options) == {}
    assert chase.cinematic_events == "off"

    wide = normalize_camera_config({
        "pipeline": "physical",
        "mode": "wide",
    })
    assert wide.physical_policy is WIDE_POLICY

    explicit_off = normalize_camera_config({
        "pipeline": "physical",
        "mode": "wide",
        "cinematic_events": "off",
    })
    assert explicit_off.cinematic_events == "off"

    cinematic = normalize_camera_config({
        "pipeline": "physical",
        "mode": "wide",
        "cinematic_events": "fold_overview_v1",
    })
    assert cinematic.cinematic_events == "fold_overview_v1"


def test_physical_timing_validation():
    uniform = normalize_camera_config({
        "pipeline": "physical",
        "timing_mode": "uniform",
    })
    assert uniform.timing_mode == "uniform"

    curvature = normalize_camera_config({
        "pipeline": "physical",
        "timing_mode": "curvature",
    })
    assert curvature.timing_mode == "curvature"

    assert_raises_value_error(
        {"pipeline": "physical", "timing_mode": "eased"},
        "camera.timing_mode",
    )

    assert normalize_camera_config({
        "pipeline": "physical",
        "curvature_weight": 0,
    }).curvature_weight == 0.0
    assert normalize_camera_config({
        "pipeline": "physical",
        "curvature_weight": 7.5,
    }).curvature_weight == 7.5

    invalid_weights = (
        -1,
        float("nan"),
        float("inf"),
        float("-inf"),
        "5",
        True,
        False,
    )

    for weight in invalid_weights:
        assert_raises_value_error(
            {
                "pipeline": "physical",
                "curvature_weight": weight,
            },
            "camera.curvature_weight",
        )


def test_pipeline_specific_options_are_not_silent():
    assert_raises_value_error(
        {"timing_mode": "curvature"},
        "Camera pipeline 'legacy'",
    )
    assert_raises_value_error(
        {"curvature_weight": 5},
        "Camera pipeline 'legacy'",
    )
    assert_raises_value_error(
        {"pipeline": "physical", "height": 230},
        "Camera pipeline 'physical'",
    )
    assert_raises_value_error(
        {"pipeline": "physical", "turn_start_degrees": 20},
        "Camera pipeline 'physical'",
    )
    assert_raises_value_error(
        {"cinematic_events": "fold_overview_v1"},
        "Camera pipeline 'legacy'",
    )
    assert_raises_value_error(
        {
            "pipeline": "physical",
            "mode": "chase",
            "cinematic_events": "fold_overview_v1",
        },
        "requires camera.pipeline 'physical' and camera.mode 'wide'",
    )
    assert_raises_value_error(
        {
            "pipeline": "physical",
            "mode": "wide",
            "cinematic_events": "other",
        },
        "camera.cinematic_events",
    )


def test_task_options_legacy_equivalence():
    import os
    os.environ.setdefault("MAPTILER_KEY", "test-key")
    import task

    legacy_raw = {
        "mode": "chase",
        "height": 110,
        "distance": 175,
        "look_ahead": 110,
        "pitch": 58,
    }
    options = task.get_options({"camera": legacy_raw})
    assert options["camera_pipeline"] == LEGACY_PIPELINE
    assert options["camera_mode"] == "chase"
    assert options["camera"] == legacy_raw

def main():
    test_defaults_and_legacy_preservation()
    test_pipeline_and_mode_validation()
    test_physical_defaults_and_policies()
    test_physical_timing_validation()
    test_pipeline_specific_options_are_not_silent()
    test_task_options_legacy_equivalence()
    print("Camera configuration tests passed.")


if __name__ == "__main__":
    main()
