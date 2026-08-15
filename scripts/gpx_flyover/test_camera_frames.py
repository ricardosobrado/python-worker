import math

from cameras import create_camera


ROUTE_POINTS = [
    (41.1000, -8.6000, 100.0),
    (41.1005, -8.5995, 101.0),
    (41.1010, -8.5990, 102.0),
    (41.1015, -8.5985, 103.0),
    (41.1020, -8.5980, 104.0),
]


STRAIGHT_ROUTE = [
    (41.1000, -8.6000, 100.0),
    (41.1005, -8.6000, 100.0),
    (41.1010, -8.6000, 100.0),
    (41.1015, -8.6000, 100.0),
    (41.1020, -8.6000, 100.0),
]


GENTLE_BEND_ROUTE = [
    (41.1000, -8.6000, 100.0),
    (41.1005, -8.6000, 100.0),
    (41.1010, -8.6000, 100.0),
    (41.101433, -8.599750, 100.0),
    (41.101866, -8.599500, 100.0),
]


SHARP_TURN_ROUTE = [
    (41.1000, -8.6000, 100.0),
    (41.1005, -8.6000, 100.0),
    (41.1010, -8.6000, 100.0),
    (41.1010, -8.5995, 100.0),
    (41.1010, -8.5990, 100.0),
]


REQUIRED_FRAME_FIELDS = {
    "camera_lat",
    "camera_lon",
    "camera_altitude",
    "center_lat",
    "center_lon",
    "center_altitude",
    "target_lat",
    "target_lon",
    "target_altitude",
    "runner_lat",
    "runner_lon",
    "runner_altitude",
    "bearing",
    "pitch",
}


def assert_valid_coordinate(
    latitude: float,
    longitude: float,
):
    assert math.isfinite(latitude)
    assert math.isfinite(longitude)
    assert -90 <= latitude <= 90
    assert -180 <= longitude <= 180


def assert_frame_contract(
    frame: dict[str, float],
    point: tuple[float, float, float],
):
    assert REQUIRED_FRAME_FIELDS <= frame.keys()

    assert (
        frame["runner_lat"],
        frame["runner_lon"],
        frame["runner_altitude"],
    ) == point

    assert_valid_coordinate(
        frame["camera_lat"],
        frame["camera_lon"],
    )

    assert math.isfinite(
        frame["camera_altitude"]
    )

    assert_valid_coordinate(
        frame["center_lat"],
        frame["center_lon"],
    )

    assert (
        frame["center_lat"],
        frame["center_lon"],
        frame["center_altitude"],
    ) in ROUTE_POINTS

    assert_valid_coordinate(
        frame["target_lat"],
        frame["target_lon"],
    )

    assert (
        frame["target_lat"],
        frame["target_lon"],
        frame["target_altitude"] - 10,
    ) in ROUTE_POINTS

    assert math.isfinite(frame["bearing"])
    assert 0 <= frame["bearing"] < 360

    assert math.isfinite(frame["pitch"])


def test_camera_mode(
    mode: str,
    expected_class_name: str,
    expected_pitch: float,
    expected_first_center: tuple[float, float, float],
    expected_center_look_ahead_ratio: float | None = None,
):
    camera = create_camera(
        mode,
        {},
    )

    assert (
        camera.__class__.__name__
        == expected_class_name
    )

    if expected_center_look_ahead_ratio is not None:
        assert (
            camera.center_look_ahead_ratio
            == expected_center_look_ahead_ratio
        )

    frames = camera.build_path(
        ROUTE_POINTS
    )

    assert len(frames) == len(ROUTE_POINTS)

    assert (
        frames[0]["center_lat"],
        frames[0]["center_lon"],
        frames[0]["center_altitude"],
    ) == expected_first_center

    for frame, point in zip(
        frames,
        ROUTE_POINTS,
    ):
        assert_frame_contract(frame, point)
        assert frame["pitch"] == expected_pitch


def test_wide_center_look_ahead_ratio_override():
    camera = create_camera(
        "wide",
        {
            "center_look_ahead_ratio": 0.34,
        },
    )

    frames = camera.build_path(
        ROUTE_POINTS
    )

    assert len(frames) == len(ROUTE_POINTS)

    assert (
        frames[0]["center_lat"],
        frames[0]["center_lon"],
        frames[0]["center_altitude"],
    ) == ROUTE_POINTS[1]


def test_wide_turn_aware_center_ratio():
    camera = create_camera(
        "wide",
        {},
    )

    straight_strength = camera.calculate_turn_strength(
        STRAIGHT_ROUTE,
        2,
    )

    straight_ratio = (
        camera.calculate_effective_center_look_ahead_ratio(
            straight_strength
        )
    )

    assert math.isclose(
        straight_strength,
        0.0,
        abs_tol=0.01,
    )

    assert straight_ratio == 0.80

    gentle_strength = camera.calculate_turn_strength(
        GENTLE_BEND_ROUTE,
        2,
    )

    gentle_ratio = (
        camera.calculate_effective_center_look_ahead_ratio(
            gentle_strength
        )
    )

    assert 20 < gentle_strength < 90
    assert 0.55 < gentle_ratio < 0.80

    sharp_strength = camera.calculate_turn_strength(
        SHARP_TURN_ROUTE,
        2,
    )

    sharp_ratio = (
        camera.calculate_effective_center_look_ahead_ratio(
            sharp_strength
        )
    )

    assert math.isclose(
        sharp_strength,
        90.0,
        abs_tol=0.01,
    )

    assert math.isclose(
        sharp_ratio,
        0.55,
        abs_tol=0.01,
    )

    assert camera.calculate_turn_strength(
        STRAIGHT_ROUTE,
        0,
    ) == 0.0

    assert camera.calculate_turn_strength(
        STRAIGHT_ROUTE,
        len(STRAIGHT_ROUTE) - 1,
    ) == 0.0

    for ratio in (
        straight_ratio,
        gentle_ratio,
        sharp_ratio,
    ):
        assert math.isfinite(ratio)
        assert 0.55 <= ratio <= 0.80


def test_wide_turn_strength_wraparound():
    camera = create_camera(
        "wide",
        {},
    )

    center = (41.1000, -8.6000, 100.0)
    incoming = camera.offset_point(
        center[0],
        center[1],
        170,
        200,
    )
    outgoing = camera.offset_point(
        center[0],
        center[1],
        10,
        200,
    )

    route = [
        (incoming[0], incoming[1], 100.0),
        (incoming[0], incoming[1], 100.0),
        center,
        (outgoing[0], outgoing[1], 100.0),
        (outgoing[0], outgoing[1], 100.0),
    ]

    turn_strength = camera.calculate_turn_strength(
        route,
        2,
    )

    assert math.isclose(
        turn_strength,
        20.0,
        abs_tol=0.01,
    )


def test_wide_turn_route_centers_remain_on_route():
    camera = create_camera(
        "wide",
        {},
    )

    frames = camera.build_path(
        SHARP_TURN_ROUTE
    )

    for frame in frames:
        assert (
            frame["center_lat"],
            frame["center_lon"],
            frame["center_altitude"],
        ) in SHARP_TURN_ROUTE


def main():
    test_camera_mode(
        "chase",
        "ChaseCamera",
        58.0,
        ROUTE_POINTS[1],
    )

    test_camera_mode(
        "wide",
        "WideCamera",
        55.0,
        ROUTE_POINTS[2],
        0.80,
    )

    test_wide_center_look_ahead_ratio_override()
    test_wide_turn_aware_center_ratio()
    test_wide_turn_strength_wraparound()
    test_wide_turn_route_centers_remain_on_route()

    print("Camera frame contract tests passed.")


if __name__ == "__main__":
    main()
