"""Immutable accepted physical-camera policy values."""
from dataclasses import dataclass
TARGET_ALTITUDE_OFFSET_M = 10.0
INTEGRATION_STEP_M = 1.0
DEFAULT_CURVATURE_WEIGHT = 5.0

@dataclass(frozen=True)
class PhysicalCameraPolicy:
    name: str; height_m: float; rear_offset_m: float; look_ahead_m: float
    position_response_m: float; bearing_response_m: float; height_response_m: float
    center_ratio: float | None = None; straight_center_ratio: float | None = None; minimum_turn_center_ratio: float | None = None
    turn_start_degrees: float = 20.0; full_turn_degrees: float = 90.0; turn_window_m: float = 50.0; direction_window_m: float = 50.0

CHASE_POLICY = PhysicalCameraPolicy("chase",230.0,150.0,75.0,94.9,119.9,94.9,center_ratio=.65)
WIDE_POLICY = PhysicalCameraPolicy("wide",480.0,280.0,150.0,119.9,161.6,119.9,straight_center_ratio=.80,minimum_turn_center_ratio=.55)
