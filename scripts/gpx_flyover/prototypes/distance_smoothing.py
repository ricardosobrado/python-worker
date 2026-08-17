import math


def response_alpha(
    distance_m: float,
    response_distance_m: float,
) -> float:
    """Return distance-normalized exponential smoothing alpha."""

    if response_distance_m <= 0:
        raise ValueError("response_distance_m must be positive")

    if distance_m <= 0:
        return 0.0

    return 1.0 - math.exp(
        -distance_m / response_distance_m
    )


def smooth_value(
    previous: float | None,
    current: float,
    alpha: float,
) -> float:
    if previous is None:
        return current

    return previous + alpha * (current - previous)


def smooth_angle(
    previous: float | None,
    current: float,
    alpha: float,
) -> float:
    if previous is None:
        return current % 360

    delta = (current - previous + 180) % 360 - 180

    return (previous + alpha * delta) % 360
