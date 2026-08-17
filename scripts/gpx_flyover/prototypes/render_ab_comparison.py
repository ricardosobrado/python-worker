import argparse
import asyncio
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from urllib.parse import urlparse


PROJECT_DIR = Path(__file__).resolve().parents[1]

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from cameras import create_camera
from cameras.base import BaseCamera
from playwright.async_api import async_playwright
from prototypes.physical_trajectory import (
    CHASE_POLICY,
    WIDE_POLICY,
    PhysicalCameraTrajectory,
)
from prototypes.route_path import RoutePath
from prototypes.test_trajectory_continuity import (
    curvature_aware_distances,
    dense_distances,
    frame_metrics,
    percentile,
    sample_dense_frames,
)
from task import create_route_geojson, load_gpx_points, resample_points


FPS = 12
DURATION_SECONDS = 5
FRAME_COUNT = FPS * DURATION_SECONDS
VIEWPORT = {
    "width": 1280,
    "height": 720,
}

PRODUCTION_TEMPLATE = PROJECT_DIR / "flyover.html"

PHYSICAL_CAMERA_OPTIONS = {
    "chase": {
        "height": 230,
        "distance": 150,
        "look_ahead": 75,
    },
    "wide": {
        "height": 480,
        "distance": 280,
        "look_ahead": 150,
    },
}

UNIFIED_POLICIES = {
    "chase": CHASE_POLICY,
    "wide": WIDE_POLICY,
}


def parse_arguments():
    parser = argparse.ArgumentParser(
        description=(
            "Render an isolated GPX Flyover baseline/physical-camera "
            "A/B comparison."
        )
    )

    parser.add_argument(
        "--gpx-path",
        type=Path,
        required=True,
    )

    parser.add_argument(
        "--mode",
        choices=tuple(PHYSICAL_CAMERA_OPTIONS),
        required=True,
    )

    parser.add_argument(
        "--output-dir",
        type=Path,
        required=True,
    )

    parser.add_argument(
        "--timestamp",
        required=True,
    )

    parser.add_argument(
        "--trajectory",
        choices=(
            "legacy",
            "unified",
            "unified_timing_compare",
            "unified_curvature",
        ),
        default="legacy",
        help=(
            "Physical prototype frame source. Legacy preserves the existing "
            "v0.4.6 resampled-camera behavior. unified_timing_compare "
            "renders uniform and curvature-aware unified physical timing; "
            "unified_curvature renders one explicit curvature weight."
        ),
    )

    parser.add_argument(
        "--curvature-weight",
        type=float,
        help=(
            "Metres of route-time cost per degree of physical view-bearing "
            "change; required by unified_curvature."
        ),
    )

    arguments = parser.parse_args()

    if arguments.trajectory == "unified_curvature":
        if (
            arguments.curvature_weight is None
            or not math.isfinite(arguments.curvature_weight)
            or arguments.curvature_weight < 0.0
        ):
            parser.error(
                "unified_curvature requires a finite non-negative "
                "--curvature-weight"
            )
    elif arguments.curvature_weight is not None:
        parser.error(
            "--curvature-weight is valid only with unified_curvature"
        )

    return arguments


def assert_frame_count(frames, label):
    if len(frames) != FRAME_COUNT:
        raise RuntimeError(
            f"{label} frame count must be {FRAME_COUNT}; "
            f"received {len(frames)}."
        )


def assert_frame_is_finite(frame, label):
    for key, value in frame.items():
        if not math.isfinite(value):
            raise RuntimeError(
                f"{label} contains a non-finite {key}: {value!r}"
            )


def camera_frames(points, mode, options, label):
    frames = create_camera(mode, options).build_path(points)
    assert_frame_count(frames, label)

    for frame in frames:
        assert_frame_is_finite(frame, label)

    return frames


def unified_physical_frames(raw_points, mode):
    """Build exact physical-route samples without production resampling."""

    route = RoutePath(raw_points)
    runner_distances = [
        route.total_distance_m * index / (FRAME_COUNT - 1)
        for index in range(FRAME_COUNT)
    ]
    frames = PhysicalCameraTrajectory(
        route,
        UNIFIED_POLICIES[mode],
    ).build_frames(runner_distances)
    assert_frame_count(frames, "Unified physical camera frames")

    for frame in frames:
        assert_frame_is_finite(frame, "Unified physical camera frames")

    return route, runner_distances, frames


def assert_same_frame_state(first, second, label):
    differences = {
        key: abs(first[key] - second[key])
        for key in first
    }
    maximum_difference = max(differences.values(), default=0.0)

    if maximum_difference > 1e-9:
        raise RuntimeError(
            f"{label} is not deterministic; maximum difference "
            f"was {maximum_difference}."
        )


def timing_trajectory_diagnostics(route_distances, frames):
    """Return pure trajectory continuity metrics for a 60-frame sequence."""

    metrics = frame_metrics(route_distances, frames)
    transitions = metrics[1:]
    route_steps = [
        second - first
        for first, second in zip(route_distances, route_distances[1:])
    ]
    pitches = [frame["physical_pitch"] for frame in frames]
    camera_target_distances = [
        BaseCamera.distance_between(
            (frame["camera_lat"], frame["camera_lon"], 0.0),
            (frame["target_lat"], frame["target_lon"], 0.0),
        )
        for frame in frames
    ]

    return {
        "frame_count": len(frames),
        "route_start_m": route_distances[0],
        "route_end_m": route_distances[-1],
        "minimum_route_step_m": min(route_steps),
        "maximum_route_step_m": max(route_steps),
        "mean_route_step_m": sum(route_steps) / len(route_steps),
        "p95_route_step_m": percentile(route_steps, 95),
        "maximum_physical_view_bearing_delta": max(
            entry["view_bearing_delta"] for entry in transitions
        ),
        "p95_physical_view_bearing_delta": percentile(
            [entry["view_bearing_delta"] for entry in transitions], 95
        ),
        "maximum_trajectory_bearing_delta": max(
            entry["trajectory_bearing_delta"] for entry in transitions
        ),
        "maximum_physical_pitch_delta": max(
            entry["physical_pitch_delta"] for entry in transitions
        ),
        "maximum_camera_position_displacement_m": max(
            entry["camera_displacement"] for entry in transitions
        ),
        "minimum_physical_pitch": min(pitches),
        "maximum_physical_pitch": max(pitches),
        "minimum_camera_to_target_distance": min(camera_target_distances),
        "maximum_camera_to_target_distance": max(camera_target_distances),
        "any_physical_pitch_above_60": any(
            pitch > 60.0 for pitch in pitches
        ),
    }


def unified_timing_comparison_frames(raw_points, mode):
    """Build uniform and curvature-timed samples of one canonical trajectory.

    The dense one-metre trajectory is used only to construct the v0.4.13
    route-time cost map.  Both rendered sequences are subsequently generated
    directly by PhysicalCameraTrajectory at their selected route distances;
    no output-frame interpolation or renderer subframes are introduced.
    """

    route = RoutePath(raw_points)
    uniform_distances = [
        route.total_distance_m * index / (FRAME_COUNT - 1)
        for index in range(FRAME_COUNT)
    ]
    canonical_distances = dense_distances(route.total_distance_m)
    canonical_frames = PhysicalCameraTrajectory(
        route,
        UNIFIED_POLICIES[mode],
    ).build_frames(canonical_distances)
    curvature_distances = curvature_aware_distances(
        canonical_distances,
        canonical_frames,
    )

    for label, distances in {
        "Uniform": uniform_distances,
        "Curvature-aware": curvature_distances,
    }.items():
        if len(distances) != FRAME_COUNT:
            raise RuntimeError(f"{label} timing must contain 60 distances.")
        if distances[0] != 0.0 or distances[-1] != route.total_distance_m:
            raise RuntimeError(f"{label} timing must include route endpoints.")
        if any(
            second < first
            for first, second in zip(distances, distances[1:])
        ):
            raise RuntimeError(f"{label} timing moves backwards along route.")

    uniform_frames = PhysicalCameraTrajectory(
        route,
        UNIFIED_POLICIES[mode],
    ).build_frames(uniform_distances)
    curvature_frames = PhysicalCameraTrajectory(
        route,
        UNIFIED_POLICIES[mode],
    ).build_frames(curvature_distances)

    # Verify that querying the same physical distances uses a deterministic,
    # unchanged trajectory model.  This does not alter either render path.
    repeated_uniform_frames = PhysicalCameraTrajectory(
        route,
        UNIFIED_POLICIES[mode],
    ).build_frames(uniform_distances)
    for first, second in zip(uniform_frames, repeated_uniform_frames):
        assert_same_frame_state(first, second, "Uniform physical trajectory")

    # Keep the v0.4.13 direct-vs-canonical check as a diagnostic-only
    # equivalence guard for distances shared with the canonical path.
    canonical_uniform_frames = sample_dense_frames(
        canonical_distances,
        canonical_frames,
        uniform_distances,
    )
    maximum_camera_difference_m = max(
        BaseCamera.distance_between(
            (direct["camera_lat"], direct["camera_lon"], 0.0),
            (canonical["camera_lat"], canonical["camera_lon"], 0.0),
        )
        for direct, canonical in zip(
            uniform_frames,
            canonical_uniform_frames,
        )
    )
    if maximum_camera_difference_m > 0.05:
        raise RuntimeError(
            "Unified trajectory differs from the canonical physical path by "
            f"{maximum_camera_difference_m:.6f}m."
        )

    return {
        "uniform_physical": {
            "route_distances": uniform_distances,
            "frames": uniform_frames,
        },
        "curvature_physical": {
            "route_distances": curvature_distances,
            "frames": curvature_frames,
        },
    }


def unified_curvature_frames(raw_points, mode, weight_m_per_degree):
    """Build one direct 60-frame unified trajectory for an explicit weight."""

    route = RoutePath(raw_points)
    canonical_distances = dense_distances(route.total_distance_m)
    canonical_frames = PhysicalCameraTrajectory(
        route,
        UNIFIED_POLICIES[mode],
    ).build_frames(canonical_distances)
    runner_distances = curvature_aware_distances(
        canonical_distances,
        canonical_frames,
        weight_m_per_degree,
    )

    if len(runner_distances) != FRAME_COUNT:
        raise RuntimeError("Curvature timing must contain exactly 60 samples.")
    if runner_distances[0] != 0.0:
        raise RuntimeError("Curvature timing must start at route distance 0.")
    if runner_distances[-1] != route.total_distance_m:
        raise RuntimeError("Curvature timing must end at the route endpoint.")
    if any(
        second < first
        for first, second in zip(runner_distances, runner_distances[1:])
    ):
        raise RuntimeError("Curvature timing must not move backwards.")

    frames = PhysicalCameraTrajectory(
        route,
        UNIFIED_POLICIES[mode],
    ).build_frames(runner_distances)
    assert_frame_count(frames, "Unified curvature physical camera frames")

    for frame in frames:
        assert_frame_is_finite(frame, "Unified curvature physical camera frames")

    return runner_distances, frames


def summarize_diagnostics(
    diagnostics,
    physical_frames,
    ignored_maptiler_tile_cancellations,
):
    if not diagnostics:
        raise RuntimeError("Physical render produced no diagnostics.")

    calculated_pitches = [
        entry["calculated"]["pitch"]
        for entry in diagnostics
    ]

    actual_pitches = [
        entry["actual"]["pitch"]
        for entry in diagnostics
    ]

    zooms = [
        entry["actual"]["zoom"]
        for entry in diagnostics
    ]

    calculated_bearings = [
        entry["calculated"]["bearing"]
        for entry in diagnostics
    ]

    actual_bearings = [
        entry["actual"]["bearing"]
        for entry in diagnostics
    ]

    camera_to_target_distances = [
        BaseCamera.distance_between(
            (frame["camera_lat"], frame["camera_lon"], 0.0),
            (frame["target_lat"], frame["target_lon"], 0.0),
        )
        for frame in physical_frames
    ]

    camera_to_runner_distances = [
        BaseCamera.distance_between(
            (frame["camera_lat"], frame["camera_lon"], 0.0),
            (frame["runner_lat"], frame["runner_lon"], 0.0),
        )
        for frame in physical_frames
    ]

    maximum_bearing_delta = max(
        abs(
            (second - first + 180.0) % 360.0
            - 180.0
        )
        for first, second in zip(actual_bearings, actual_bearings[1:])
    )

    return {
        "minimum_calculated_pitch": min(calculated_pitches),
        "maximum_calculated_pitch": max(calculated_pitches),
        "minimum_actual_pitch": min(actual_pitches),
        "maximum_actual_pitch": max(actual_pitches),
        "minimum_zoom": min(zooms),
        "maximum_zoom": max(zooms),
        "minimum_calculated_bearing": min(calculated_bearings),
        "maximum_calculated_bearing": max(calculated_bearings),
        "minimum_actual_bearing": min(actual_bearings),
        "maximum_actual_bearing": max(actual_bearings),
        "maximum_actual_bearing_delta": maximum_bearing_delta,
        "minimum_camera_to_target_distance": min(
            camera_to_target_distances
        ),
        "maximum_camera_to_target_distance": max(
            camera_to_target_distances
        ),
        "minimum_camera_to_runner_distance": min(
            camera_to_runner_distances
        ),
        "maximum_camera_to_runner_distance": max(
            camera_to_runner_distances
        ),
        "any_calculated_pitch_above_60": any(
            entry["calculated"]["pitch"] > 60.0
            for entry in diagnostics
        ),
        "any_pitch_clamped": any(
            entry["flags"]["pitch_clamped"]
            for entry in diagnostics
        ),
        "any_invalid_or_non_finite_camera_state": any(
            entry["flags"]["invalid_or_non_finite_state"]
            for entry in diagnostics
        ),
        "fatal_browser_or_terrain_errors": [],
        "ignored_maptiler_tile_cancellations": (
            ignored_maptiler_tile_cancellations
        ),
    }


def is_benign_maptiler_tile_cancellation(request):
    parsed_url = urlparse(request.url)

    return (
        request.failure == "net::ERR_ABORTED"
        and parsed_url.scheme == "https"
        and parsed_url.netloc == "api.maptiler.com"
        and parsed_url.path.startswith("/tiles/")
        and request.resource_type in {
            "image",
            "fetch",
            "xhr",
        }
    )


async def render_variant(
    browser,
    html_path,
    route_geojson,
    frames,
    frame_directory,
    physical,
):
    browser_errors = []
    ignored_maptiler_tile_cancellations = []
    diagnostics = []
    page = await browser.new_page(viewport=VIEWPORT)

    try:
        def handle_request_failed(request):
            message = (
                f"requestfailed: {request.url} -> {request.failure}"
            )

            if is_benign_maptiler_tile_cancellation(request):
                ignored_maptiler_tile_cancellations.append(message)
            else:
                browser_errors.append(message)

        page.on(
            "pageerror",
            lambda error: browser_errors.append(f"pageerror: {error}"),
        )

        page.on(
            "console",
            lambda message: (
                browser_errors.append(
                    f"console {message.type}: {message.text}"
                )
                if message.type == "error"
                else None
            ),
        )

        page.on(
            "requestfailed",
            handle_request_failed,
        )

        await page.goto(
            f"file://{html_path}",
            wait_until="domcontentloaded",
        )

        await page.wait_for_function(
            "window.mapReady === true",
            timeout=30000,
        )

        if physical:
            await page.wait_for_function(
                "typeof window.setPhysicalCameraFrame === 'function'",
                timeout=30000,
            )

        await page.evaluate(
            "geojson => window.setRoute(geojson)",
            route_geojson,
        )

        await page.evaluate("window.waitForRender()")

        for index, frame in enumerate(frames):
            await page.evaluate(
                """
                camera => window.setRunnerPosition(
                    camera.runner_lon,
                    camera.runner_lat
                )
                """,
                frame,
            )

            if physical:
                await page.evaluate(
                    "camera => window.setPhysicalCameraFrame(camera)",
                    frame,
                )
            else:
                await page.evaluate(
                    """
                    camera => window.setCameraFrame(
                        camera.camera_lon,
                        camera.camera_lat,
                        camera.camera_altitude,
                        camera.center_lon,
                        camera.center_lat,
                        camera.center_altitude,
                        camera.bearing,
                        camera.pitch
                    )
                    """,
                    frame,
                )

            await page.evaluate("window.waitForRender()")

            if physical:
                diagnostic = await page.evaluate(
                    "window.getPhysicalCameraDiagnostics()"
                )

                if diagnostic["flags"]["invalid_or_non_finite_state"]:
                    raise RuntimeError(
                        f"Invalid physical camera state at frame {index}."
                    )

                diagnostics.append(diagnostic)

            await page.screenshot(
                path=str(
                    frame_directory
                    / f"frame_{index:05d}.png"
                )
            )

        if browser_errors:
            raise RuntimeError("; ".join(browser_errors))

    finally:
        await page.close()

    return {
        "diagnostics": diagnostics,
        "ignored_maptiler_tile_cancellations": len(
            ignored_maptiler_tile_cancellations
        ),
    }


def encode_video(frame_directory, output_path):
    subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-framerate",
            str(FPS),
            "-i",
            str(frame_directory / "frame_%05d.png"),
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            str(output_path),
        ],
        check=True,
    )

    if not output_path.is_file() or output_path.stat().st_size == 0:
        raise RuntimeError(f"Missing encoded output: {output_path}")


def ffprobe(output_path):
    result = subprocess.run(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=codec_name,width,height,avg_frame_rate",
            "-show_entries",
            "format=duration,size",
            "-of",
            "json",
            str(output_path),
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    return json.loads(result.stdout)


async def render_comparison(
    raw_points,
    route_geojson,
    points,
    mode,
    trajectory,
    baseline_output,
    physical_output,
):
    baseline_frames = camera_frames(
        points,
        mode,
        {},
        "Baseline camera frames",
    )

    if trajectory == "legacy":
        physical_frames = camera_frames(
            points,
            mode,
            PHYSICAL_CAMERA_OPTIONS[mode],
            "Legacy physical camera frames",
        )
    elif trajectory == "unified":
        _, _, physical_frames = unified_physical_frames(raw_points, mode)
    else:
        raise ValueError(f"Unknown physical trajectory: {trajectory}")

    maptiler_key = os.environ.get("MAPTILER_KEY")

    if not maptiler_key:
        raise RuntimeError("MAPTILER_KEY environment variable is not set")

    html_content = PRODUCTION_TEMPLATE.read_text(
        encoding="utf-8",
    ).replace(
        "{{MAPTILER_KEY}}",
        maptiler_key,
    )

    with tempfile.TemporaryDirectory() as temp_dir_name:
        temp_dir = Path(temp_dir_name)
        html_path = temp_dir / "flyover.html"

        html_path.write_text(html_content, encoding="utf-8")

        baseline_frame_directory = temp_dir / "baseline_frames"
        physical_frame_directory = temp_dir / "physical_frames"
        baseline_frame_directory.mkdir()
        physical_frame_directory.mkdir()

        async with async_playwright() as playwright:
            browser = await playwright.chromium.launch()

            try:
                baseline_result = await render_variant(
                    browser,
                    html_path,
                    route_geojson,
                    baseline_frames,
                    baseline_frame_directory,
                    physical=False,
                )

                physical_result = await render_variant(
                    browser,
                    html_path,
                    route_geojson,
                    physical_frames,
                    physical_frame_directory,
                    physical=True,
                )

            finally:
                await browser.close()

        encode_video(baseline_frame_directory, baseline_output)
        encode_video(physical_frame_directory, physical_output)

    return summarize_diagnostics(
        physical_result["diagnostics"],
        physical_frames,
        {
            "baseline": (
                baseline_result[
                    "ignored_maptiler_tile_cancellations"
                ]
            ),
            (
                "unified_physical"
                if trajectory == "unified"
                else "physical_camera"
            ): (
                physical_result[
                    "ignored_maptiler_tile_cancellations"
                ]
            ),
        },
    )


async def render_unified_timing_comparison(
    raw_points,
    route_geojson,
    mode,
    uniform_output,
    curvature_output,
):
    sequences = unified_timing_comparison_frames(raw_points, mode)

    maptiler_key = os.environ.get("MAPTILER_KEY")
    if not maptiler_key:
        raise RuntimeError("MAPTILER_KEY environment variable is not set")

    html_content = PRODUCTION_TEMPLATE.read_text(encoding="utf-8").replace(
        "{{MAPTILER_KEY}}",
        maptiler_key,
    )

    results = {}
    with tempfile.TemporaryDirectory() as temp_dir_name:
        temp_dir = Path(temp_dir_name)
        html_path = temp_dir / "flyover.html"
        html_path.write_text(html_content, encoding="utf-8")

        async with async_playwright() as playwright:
            browser = await playwright.chromium.launch()
            try:
                for name, sequence in sequences.items():
                    frame_directory = temp_dir / f"{name}_frames"
                    frame_directory.mkdir()
                    results[name] = await render_variant(
                        browser,
                        html_path,
                        route_geojson,
                        sequence["frames"],
                        frame_directory,
                        physical=True,
                    )
                    output_path = (
                        uniform_output
                        if name == "uniform_physical"
                        else curvature_output
                    )
                    encode_video(frame_directory, output_path)
            finally:
                await browser.close()

    summary = {}
    for name, sequence in sequences.items():
        frame_diagnostics = summarize_diagnostics(
            results[name]["diagnostics"],
            sequence["frames"],
            {name: results[name]["ignored_maptiler_tile_cancellations"]},
        )
        frame_diagnostics["trajectory_timing"] = timing_trajectory_diagnostics(
            sequence["route_distances"],
            sequence["frames"],
        )
        summary[name] = frame_diagnostics

    return summary


async def render_unified_curvature(
    raw_points,
    route_geojson,
    mode,
    weight_m_per_degree,
    output_path,
):
    route_distances, frames = unified_curvature_frames(
        raw_points,
        mode,
        weight_m_per_degree,
    )
    maptiler_key = os.environ.get("MAPTILER_KEY")

    if not maptiler_key:
        raise RuntimeError("MAPTILER_KEY environment variable is not set")

    html_content = PRODUCTION_TEMPLATE.read_text(encoding="utf-8").replace(
        "{{MAPTILER_KEY}}",
        maptiler_key,
    )

    with tempfile.TemporaryDirectory() as temp_dir_name:
        temp_dir = Path(temp_dir_name)
        html_path = temp_dir / "flyover.html"
        frame_directory = temp_dir / "curvature_frames"
        html_path.write_text(html_content, encoding="utf-8")
        frame_directory.mkdir()

        async with async_playwright() as playwright:
            browser = await playwright.chromium.launch()
            try:
                result = await render_variant(
                    browser,
                    html_path,
                    route_geojson,
                    frames,
                    frame_directory,
                    physical=True,
                )
            finally:
                await browser.close()

        encode_video(frame_directory, output_path)

    diagnostics = summarize_diagnostics(
        result["diagnostics"],
        frames,
        {
            "curvature_physical": result[
                "ignored_maptiler_tile_cancellations"
            ]
        },
    )
    diagnostics["curvature_weight_m_per_degree"] = weight_m_per_degree
    diagnostics["trajectory_timing"] = timing_trajectory_diagnostics(
        route_distances,
        frames,
    )

    return diagnostics


def main():
    arguments = parse_arguments()

    if not arguments.gpx_path.is_file():
        raise FileNotFoundError(
            f"GPX input does not exist: {arguments.gpx_path}"
        )

    arguments.output_dir.mkdir(parents=True, exist_ok=False)

    raw_points = load_gpx_points(arguments.gpx_path)
    route_geojson = create_route_geojson(raw_points)
    stem = arguments.gpx_path.stem
    prefix = f"{stem}_{arguments.mode}_{arguments.timestamp}"
    summary = {
        "input": {
            "gpx_path": str(arguments.gpx_path),
            "mode": arguments.mode,
            "trajectory": arguments.trajectory,
            "duration_seconds": DURATION_SECONDS,
            "fps": FPS,
            "frame_count": FRAME_COUNT,
            "viewport": VIEWPORT,
            "curvature_weight_m_per_degree": arguments.curvature_weight,
        },
    }

    if arguments.trajectory == "unified_timing_compare":
        uniform_output = arguments.output_dir / (
            f"{prefix}_uniform_physical.mp4"
        )
        curvature_output = arguments.output_dir / (
            f"{prefix}_curvature_physical.mp4"
        )
        timing_diagnostics = asyncio.run(
            render_unified_timing_comparison(
                raw_points,
                route_geojson,
                arguments.mode,
                uniform_output,
                curvature_output,
            )
        )
        summary["outputs"] = {
            "uniform_physical": {
                "path": str(uniform_output),
                "ffprobe": ffprobe(uniform_output),
            },
            "curvature_physical": {
                "path": str(curvature_output),
                "ffprobe": ffprobe(curvature_output),
            },
        }
        summary["physical_diagnostics"] = timing_diagnostics
    elif arguments.trajectory == "unified_curvature":
        weight_label = (
            f"{arguments.curvature_weight:g}".replace(".", "_")
        )
        physical_suffix = f"curvature_w{weight_label}"
        physical_output = arguments.output_dir / (
            f"{prefix}_{physical_suffix}.mp4"
        )
        physical_diagnostics = asyncio.run(
            render_unified_curvature(
                raw_points,
                route_geojson,
                arguments.mode,
                arguments.curvature_weight,
                physical_output,
            )
        )
        summary["outputs"] = {
            physical_suffix: {
                "path": str(physical_output),
                "ffprobe": ffprobe(physical_output),
            },
        }
        summary["physical_diagnostics"] = physical_diagnostics
    else:
        points = resample_points(raw_points, FRAME_COUNT)
        if len(points) != FRAME_COUNT:
            raise RuntimeError(
                f"Resampling must produce {FRAME_COUNT} points; "
                f"received {len(points)}."
            )

        baseline_output = arguments.output_dir / f"{prefix}_baseline.mp4"
        physical_suffix = (
            "unified_physical"
            if arguments.trajectory == "unified"
            else "physical_camera"
        )
        physical_output = arguments.output_dir / (
            f"{prefix}_{physical_suffix}.mp4"
        )
        physical_diagnostics = asyncio.run(
            render_comparison(
                raw_points,
                route_geojson,
                points,
                arguments.mode,
                arguments.trajectory,
                baseline_output,
                physical_output,
            )
        )
        summary["outputs"] = {
            "baseline": {
                "path": str(baseline_output),
                "ffprobe": ffprobe(baseline_output),
            },
            physical_suffix: {
                "path": str(physical_output),
                "ffprobe": ffprobe(physical_output),
            },
        }
        summary["physical_diagnostics"] = physical_diagnostics

    summary_path = arguments.output_dir / "summary.json"
    summary_path.write_text(
        json.dumps(summary, indent=2, sort_keys=True),
        encoding="utf-8",
    )

    print(json.dumps(summary, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
