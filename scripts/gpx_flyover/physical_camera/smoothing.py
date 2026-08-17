"""Distance-response smoothing primitives."""
import math

def response_alpha(distance_m, response_distance_m):
    if response_distance_m <= 0: raise ValueError("response_distance_m must be positive")
    return 0.0 if distance_m <= 0 else 1.0 - math.exp(-distance_m / response_distance_m)

def shortest_angle_delta(first, second): return (second - first + 180.0) % 360.0 - 180.0
def smooth_value(previous, current, alpha): return current if previous is None else previous + alpha * (current - previous)
def smooth_angle(previous, current, alpha): return current % 360.0 if previous is None else (previous + alpha * shortest_angle_delta(previous, current)) % 360.0
def smooth_longitude(previous, current, alpha): return (previous + alpha * shortest_angle_delta(previous, current) + 180.0) % 360.0 - 180.0
