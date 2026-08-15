import math

from cameras import create_camera


ROUTE_POINTS = [
    (41.1000, -8.6000, 100.0),
    (41.1005, -8.5995, 101.0),
    (41.1010, -8.5990, 102.0),
    (41.1015, -8.5985, 103.0),
    (41.1020, -8.5980, 104.0),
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
):
    camera = create_camera(
        mode,
        {},
    )

    assert (
        camera.__class__.__name__
        == expected_class_name
    )

    frames = camera.build_path(
        ROUTE_POINTS
    )

    assert len(frames) == len(ROUTE_POINTS)

    for frame, point in zip(
        frames,
        ROUTE_POINTS,
    ):
        assert_frame_contract(frame, point)
        assert frame["pitch"] == expected_pitch


def main():
    test_camera_mode(
        "chase",
        "ChaseCamera",
        58.0,
    )

    test_camera_mode(
        "wide",
        "WideCamera",
        58.0,
    )

    print("Camera frame contract tests passed.")


if __name__ == "__main__":
    main()
