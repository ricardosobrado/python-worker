from .base import BaseCamera
from .chase import ChaseCamera
from .wide import WideCamera


def create_camera(
    mode: str,
    options: dict,
) -> BaseCamera:

    if mode == "chase":
        return ChaseCamera(options)

    if mode == "wide":
        return WideCamera(options)

    raise ValueError(
        f"Unknown camera mode: {mode}"
    )
