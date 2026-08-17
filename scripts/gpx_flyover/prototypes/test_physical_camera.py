import asyncio
import json
import math
import os
import sys
import tempfile
from pathlib import Path


PROJECT_DIR = Path(__file__).resolve().parents[1]

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from cameras import create_camera
from playwright.async_api import async_playwright


ROUTE_START = (41.1000, -8.6000, 100.0)
ROUTE_POINT_SPACING_METERS = 10
ROUTE_POINT_COUNT = 121
CANDIDATE_FRAME_INDEX = 60
SETTLED_FRAME_INDEX = 80


CANDIDATES = {
    "chase_a": {
        "mode": "chase",
        "height": 230,
        "distance": 150,
        "look_ahead": 75,
    },
    "chase_b": {
        "mode": "chase",
        "height": 260,
        "distance": 160,
        "look_ahead": 80,
    },
    "chase_c": {
        "mode": "chase",
        "height": 280,
        "distance": 175,
        "look_ahead": 80,
    },
    "wide_a": {
        "mode": "wide",
        "height": 430,
        "distance": 250,
        "look_ahead": 130,
    },
    "wide_b": {
        "mode": "wide",
        "height": 480,
        "distance": 280,
        "look_ahead": 150,
    },
    "wide_c": {
        "mode": "wide",
        "height": 550,
        "distance": 300,
        "look_ahead": 160,
    },
}


PREFERRED_CANDIDATES = {
    "chase": "chase_a",
    "wide": "wide_b",
}


def build_route(route_shape: str):
    route_builder = create_camera("chase", {})
    latitude, longitude, elevation = ROUTE_START
    points = [(latitude, longitude, elevation)]

    for index in range(1, ROUTE_POINT_COUNT):
        if index <= 40 or route_shape == "straight":
            bearing = 0
        elif route_shape == "gentle_bend":
            bearing = 20
        elif route_shape == "sharp_turn":
            bearing = 90
        else:
            raise ValueError(f"Unknown route shape: {route_shape}")

        latitude, longitude = route_builder.offset_point(
            latitude,
            longitude,
            bearing,
            ROUTE_POINT_SPACING_METERS,
        )

        points.append((latitude, longitude, elevation))

    return points


ROUTES = {
    "straight": build_route("straight"),
    "gentle_bend": build_route("gentle_bend"),
    "sharp_turn": build_route("sharp_turn"),
}


def camera_options(candidate):
    return {
        "height": candidate["height"],
        "distance": candidate["distance"],
        "look_ahead": candidate["look_ahead"],
    }


def assert_valid_result(result):
    for state_name in ("calculated", "actual"):
        state = result[state_name]
        center = state["center"]

        assert len(center) == 2
        assert all(math.isfinite(value) for value in center)
        assert -180 <= center[0] <= 180
        assert -90 <= center[1] <= 90

        for field in ("zoom", "bearing", "pitch"):
            assert math.isfinite(state[field])

        assert 0 <= state["zoom"] <= 22
        assert 0 <= state["pitch"] <= 90

    assert result["flags"]["non_finite_values"] is False
    assert result["flags"]["calculated_zoom_extreme"] is False
    assert result["flags"]["actual_zoom_extreme"] is False


def build_case(candidate_name, route_name, frame_index):
    candidate = CANDIDATES[candidate_name]
    camera = create_camera(
        candidate["mode"],
        camera_options(candidate),
    )

    frame = camera.build_path(ROUTES[route_name])[frame_index]

    horizontal_distance = camera.distance_between(
        (
            frame["camera_lat"],
            frame["camera_lon"],
            0,
        ),
        (
            frame["target_lat"],
            frame["target_lon"],
            0,
        ),
    )

    vertical_drop = (
        frame["camera_altitude"]
        - frame["target_altitude"]
    )

    return {
        "candidate": candidate_name,
        "mode": candidate["mode"],
        "route": route_name,
        "frame": frame,
        "height": candidate["height"],
        "distance": candidate["distance"],
        "look_ahead": candidate["look_ahead"],
        "horizontal_camera_to_target_distance": horizontal_distance,
        "vertical_drop": vertical_drop,
    }


def assert_unclamped(result):
    assert result["flags"]["calculated_pitch_above_60"] is False
    assert result["flags"]["actual_pitch_clamped"] is False
    assert result["flags"]["actual_pitch_above_60"] is False
    assert math.isclose(
        result["actual"]["pitch"],
        result["calculated"]["pitch"],
        abs_tol=0.000001,
    )
    assert math.isclose(
        result["actual"]["zoom"],
        result["calculated"]["zoom"],
        abs_tol=0.000001,
    )


def assert_preferred_pitch(mode, result):
    pitch = result["calculated"]["pitch"]

    if mode == "chase":
        assert 50 <= pitch <= 58
    elif mode == "wide":
        assert 42 <= pitch <= 52
    else:
        raise ValueError(f"Unknown camera mode: {mode}")


async def main():
    template_path = Path(__file__).parent / "physical_camera.html"
    maptiler_key = os.environ.get("MAPTILER_KEY")

    if not maptiler_key:
        raise RuntimeError("MAPTILER_KEY environment variable is not set")

    html_content = template_path.read_text(
        encoding="utf-8",
    ).replace(
        "{{MAPTILER_KEY}}",
        maptiler_key,
    )

    browser_errors = []
    candidate_results = []
    preferred_results = []

    with tempfile.TemporaryDirectory() as temp_dir_name:
        html_path = Path(temp_dir_name) / "physical_camera.html"

        html_path.write_text(
            html_content,
            encoding="utf-8",
        )

        async with async_playwright() as playwright:
            browser = await playwright.chromium.launch()

            try:
                page = await browser.new_page(
                    viewport={
                        "width": 1280,
                        "height": 720,
                    }
                )

                page.on(
                    "pageerror",
                    lambda error: browser_errors.append(str(error)),
                )

                await page.goto(
                    f"file://{html_path}",
                    wait_until="domcontentloaded",
                )

                await page.wait_for_function(
                    "window.mapReady === true",
                    timeout=30000,
                )

                api_available = await page.evaluate(
                    "typeof map.calculateCameraOptionsFromTo === 'function'"
                )

                assert api_available

                for candidate_name in CANDIDATES:
                    case = build_case(
                        candidate_name,
                        "straight",
                        CANDIDATE_FRAME_INDEX,
                    )

                    result = await page.evaluate(
                        "frame => window.runPhysicalCameraDiagnostic(frame)",
                        case["frame"],
                    )

                    assert_valid_result(result)
                    assert_unclamped(result)

                    case["result"] = result
                    del case["frame"]
                    candidate_results.append(case)

                for mode, candidate_name in PREFERRED_CANDIDATES.items():
                    for route_name in ROUTES:
                        case = build_case(
                            candidate_name,
                            route_name,
                            SETTLED_FRAME_INDEX,
                        )

                        result = await page.evaluate(
                            "frame => window.runPhysicalCameraDiagnostic(frame)",
                            case["frame"],
                        )

                        assert_valid_result(result)
                        assert_unclamped(result)
                        assert_preferred_pitch(mode, result)

                        case["result"] = result
                        del case["frame"]
                        preferred_results.append(case)

                for route_name in ROUTES:
                    chase_result = next(
                        entry
                        for entry in preferred_results
                        if (
                            entry["mode"] == "chase"
                            and entry["route"] == route_name
                        )
                    )

                    wide_result = next(
                        entry
                        for entry in preferred_results
                        if (
                            entry["mode"] == "wide"
                            and entry["route"] == route_name
                        )
                    )

                    assert (
                        chase_result["result"]["calculated"]["zoom"]
                        > wide_result["result"]["calculated"]["zoom"]
                    )

                assert CANDIDATES["chase_a"]["height"] < (
                    CANDIDATES["wide_b"]["height"]
                )

                assert CANDIDATES["chase_a"]["distance"] < (
                    CANDIDATES["wide_b"]["distance"]
                )

                if browser_errors:
                    raise AssertionError(
                        "Browser errors: "
                        + "; ".join(browser_errors)
                    )

            finally:
                await browser.close()

    print("Physical camera geometry search passed.")

    for result in candidate_results:
        print("CANDIDATE " + json.dumps(result, sort_keys=True))

    for result in preferred_results:
        print("PREFERRED " + json.dumps(result, sort_keys=True))


if __name__ == "__main__":
    asyncio.run(main())
