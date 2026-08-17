"""Validated physical-camera core. Not wired into the legacy task pipeline."""
from .route_path import RoutePath, RoutePoint
from .policies import PhysicalCameraPolicy, CHASE_POLICY, WIDE_POLICY
from .trajectory import PhysicalCameraTrajectory
from .timing import uniform_distances, curvature_aware_distances

__all__ = ["RoutePath", "RoutePoint", "PhysicalCameraPolicy", "CHASE_POLICY", "WIDE_POLICY", "PhysicalCameraTrajectory", "uniform_distances", "curvature_aware_distances"]
