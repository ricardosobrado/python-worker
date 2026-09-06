"""Validated physical-camera core. Not wired into the legacy task pipeline."""
from .route_path import RoutePath, RoutePoint
from .policies import PhysicalCameraPolicy, CHASE_POLICY, WIDE_POLICY
from .trajectory import PhysicalCameraTrajectory
from .timing import uniform_distances, curvature_aware_distances
from .canonical_data import CanonicalPhysicalData, build_canonical_physical_data
from .cinematic_events import FOLD_OVERVIEW_V1
from .frame_planner import CinematicPlanResult, build_cinematic_plan

__all__ = [
    "RoutePath", "RoutePoint", "PhysicalCameraPolicy", "CHASE_POLICY",
    "WIDE_POLICY", "PhysicalCameraTrajectory", "uniform_distances",
    "curvature_aware_distances", "CanonicalPhysicalData",
    "build_canonical_physical_data", "FOLD_OVERVIEW_V1",
    "CinematicPlanResult", "build_cinematic_plan",
]
