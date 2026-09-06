import asyncio
import math
import os
import subprocess
import tempfile
from pathlib import Path

import gpxpy
import numpy as np
from playwright.async_api import async_playwright

from cameras import create_camera
from cameras.base import BaseCamera
from camera_config import normalize_camera_config
from physical_camera import (
    FOLD_OVERVIEW_V1,
    PhysicalCameraTrajectory,
    RoutePath,
    build_cinematic_plan,
    curvature_aware_distances,
    uniform_distances,
)


DESCRIPTION = (
    "Generates a 3D drone-style flyover "
    "video from a GPX running track"
)


MAPTILER_KEY = os.environ["MAPTILER_KEY"]

HTML_TEMPLATE = (
    Path(__file__).parent
    / "flyover.html"
)


# ---------------------------------------------------------
# Defaults
# ---------------------------------------------------------

DEFAULT_FPS = 12
DEFAULT_DURATION_SECONDS = 15

PHYSICAL_FRAME_NUMERIC_FIELDS = ("camera_lat", "camera_lon", "camera_altitude", "target_lat", "target_lon", "target_altitude", "center_lat", "center_lon", "center_altitude", "runner_lat", "runner_lon", "runner_altitude", "bearing", "physical_pitch")


# ---------------------------------------------------------
# GPX
# ---------------------------------------------------------

def load_gpx_points(gpx_path: Path):

    with gpx_path.open(
        "r",
        encoding="utf-8",
    ) as file:

        gpx = gpxpy.parse(file)

    points = []

    for track in gpx.tracks:

        for segment in track.segments:

            for point in segment.points:

                points.append(
                    (
                        point.latitude,
                        point.longitude,
                        point.elevation or 0,
                    )
                )

    if len(points) < 2:

        raise ValueError(
            "GPX file does not contain "
            "enough track points."
        )

    return points


def create_route_geojson(points):

    coordinates = []

    for latitude, longitude, elevation in points:

        coordinates.append(
            [
                longitude,
                latitude,
                elevation,
            ]
        )

    return {

        "type": "FeatureCollection",

        "features": [

            {

                "type": "Feature",

                "properties": {},

                "geometry": {

                    "type": "LineString",

                    "coordinates": coordinates,

                },

            }

        ],

    }


# ---------------------------------------------------------
# GPX resampling
# ---------------------------------------------------------

def resample_points(
    points,
    count,
):

    if len(points) < 2:

        raise ValueError(
            "At least two GPX points "
            "are required."
        )

    indexes = np.linspace(
        0,
        len(points) - 1,
        count,
    )

    source_indexes = np.arange(
        len(points)
    )

    lats = np.interp(
        indexes,
        source_indexes,
        [
            point[0]
            for point in points
        ],
    )

    lons = np.interp(
        indexes,
        source_indexes,
        [
            point[1]
            for point in points
        ],
    )

    elevations = np.interp(
        indexes,
        source_indexes,
        [
            point[2]
            for point in points
        ],
    )

    return list(
        zip(
            lats,
            lons,
            elevations,
        )
    )


# ---------------------------------------------------------
# Options
# ---------------------------------------------------------

def get_options(options: dict):

    camera = options.get(
        "camera",
        {},
    )

    video = options.get(
        "video",
        {},
    )

    camera_config = normalize_camera_config(
        camera,
    )

    fps = int(
        video.get(
            "fps",
            DEFAULT_FPS,
        )
    )

    duration = float(
        video.get(
            "duration",
            DEFAULT_DURATION_SECONDS,
        )
    )

    return {

        "camera": dict(
            camera_config.legacy_options
        ),

        "camera_mode": camera_config.mode,

        "camera_pipeline": camera_config.pipeline,

        "physical_camera_config": camera_config,

        "fps": fps,

        "duration": duration,

    }


def _validate_physical_frames(frames, distances, route, frame_count):
    if len(frames) != frame_count or len(distances) != frame_count:
        raise RuntimeError("Physical camera frame count does not match the requested frame count.")
    if not distances or not math.isclose(distances[0], 0.0, abs_tol=1e-9) or not math.isclose(distances[-1], route.total_distance_m, abs_tol=1e-9):
        raise RuntimeError("Physical route distances must span the route endpoints.")
    if any(current < previous for previous, current in zip(distances, distances[1:])):
        raise RuntimeError("Physical route distances must be monotonic.")
    for index, frame in enumerate(frames):
        for field in PHYSICAL_FRAME_NUMERIC_FIELDS:
            value = frame.get(field)
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise RuntimeError(f"Physical camera frame {index} contains an invalid {field}.")
        for latitude_field, longitude_field in (("camera_lat", "camera_lon"), ("target_lat", "target_lon"), ("center_lat", "center_lon"), ("runner_lat", "runner_lon")):
            if not -90.0 <= frame[latitude_field] <= 90.0 or not -180.0 <= frame[longitude_field] <= 180.0:
                raise RuntimeError(f"Physical camera frame {index} contains invalid coordinates.")


def build_physical_camera_frames(raw_points, frame_count, config):
    """Build validated physical frames and their cumulative route distances."""
    if config.pipeline != "physical":
        raise ValueError("Physical frame construction requires the physical pipeline.")
    route = RoutePath(raw_points)
    if config.timing_mode == "uniform":
        distances = uniform_distances(route.total_distance_m, frame_count)
    elif config.timing_mode == "curvature":
        canonical_distances = uniform_distances(route.total_distance_m, max(2, int(math.ceil(route.total_distance_m)) + 1))
        canonical_frames = PhysicalCameraTrajectory(route, config.physical_policy).build_frames(canonical_distances)
        distances = curvature_aware_distances(canonical_distances, canonical_frames, frame_count, config.curvature_weight)
    else:
        raise ValueError(f"Unsupported physical timing mode: {config.timing_mode}")
    frames = PhysicalCameraTrajectory(route, config.physical_policy).build_frames(distances)
    _validate_physical_frames(frames, distances, route, frame_count)
    return distances, frames


def physical_frame_diagnostics(frames):
    pitches = [frame["physical_pitch"] for frame in frames]
    target_distances = [BaseCamera.distance_between((frame["camera_lat"], frame["camera_lon"], 0.0), (frame["target_lat"], frame["target_lon"], 0.0)) for frame in frames]
    bearings = [BaseCamera.bearing_between((frame["camera_lat"], frame["camera_lon"], 0.0), (frame["target_lat"], frame["target_lon"], 0.0)) for frame in frames]
    deltas = [abs((current - previous + 180.0) % 360.0 - 180.0) for previous, current in zip(bearings, bearings[1:])]
    return {"minimum_physical_pitch": min(pitches), "maximum_physical_pitch": max(pitches), "minimum_camera_to_target_distance": min(target_distances), "maximum_camera_to_target_distance": max(target_distances), "maximum_physical_view_bearing_delta": max(deltas, default=0.0), "any_physical_pitch_above_60": any(pitch > 60.0 for pitch in pitches), "any_renderer_pitch_clamped": False, "any_invalid_renderer_state": False}


def _validate_physical_renderer_diagnostics(diagnostics):
    for state in ("calculated", "actual"):
        values = diagnostics.get(state)
        center = values.get("center") if isinstance(values, dict) else None
        if not isinstance(center, list) or len(center) != 2 or not all(isinstance(value, (int, float)) and math.isfinite(value) for value in center) or not -180.0 <= center[0] <= 180.0 or not -90.0 <= center[1] <= 90.0:
            raise RuntimeError(f"Physical renderer returned an invalid {state} center.")
        for field in ("zoom", "bearing", "pitch"):
            value = values.get(field)
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise RuntimeError(f"Physical renderer returned an invalid {state} {field}.")


# ---------------------------------------------------------
# Render video
# ---------------------------------------------------------

async def render_video(
    gpx_path: Path,
    output_path: Path,
    options: dict,
):

    fps = options["fps"]

    duration = options["duration"]

    camera_options = options["camera"]

    camera_mode = options["camera_mode"]

    camera_pipeline = options["camera_pipeline"]

    physical_config = options["physical_camera_config"]


    # -----------------------------------------------------
    # Load GPX
    # -----------------------------------------------------

    raw_points = load_gpx_points(
        gpx_path
    )


    # -----------------------------------------------------
    # Create route GeoJSON
    # -----------------------------------------------------

    route_geojson = create_route_geojson(
        raw_points
    )


    # -----------------------------------------------------
    # Calculate frame count
    # -----------------------------------------------------

    frame_count = max(
        2,
        int(
            fps * duration
        ),
    )


    physical_diagnostics = None
    cinematic_diagnostics = None
    renderer_calculated_pitches = []
    renderer_actual_pitches = []
    renderer_bearing_errors = []
    renderer_pitch_errors = []

    if camera_pipeline == "legacy":

        # -------------------------------------------------
        # Resample GPX
        #
        # We create one GPX point per video frame.
        # -------------------------------------------------

        points = resample_points(
            raw_points,
            frame_count,
        )


        # -------------------------------------------------
        # Create camera
        #
        # The renderer does not know how the camera works.
        #
        # This is the important v0.4 architectural change.
        # -------------------------------------------------

        camera = create_camera(
            camera_mode,
            camera_options,
        )


        # -------------------------------------------------
        # Build camera path
        # -------------------------------------------------

        camera_frames = camera.build_path(
            points
        )

    elif camera_pipeline == "physical":
        if physical_config.cinematic_events == FOLD_OVERVIEW_V1.name:
            route = RoutePath(raw_points)
            cinematic_plan = build_cinematic_plan(
                route,
                physical_config.physical_policy,
                frame_count,
                fps,
                physical_config.timing_mode,
                physical_config.curvature_weight,
                FOLD_OVERVIEW_V1,
            )
            camera_distances = cinematic_plan.runner_distances
            camera_frames = cinematic_plan.frames
            _validate_physical_frames(
                camera_frames,
                camera_distances,
                route,
                frame_count,
            )
            cinematic_diagnostics = cinematic_plan.diagnostics
        else:
            _, camera_frames = build_physical_camera_frames(
                raw_points,
                frame_count,
                physical_config,
            )
        physical_diagnostics = physical_frame_diagnostics(
            camera_frames,
        )

    else:
        raise RuntimeError(
            f"Unsupported camera pipeline: {camera_pipeline}"
        )


    # -----------------------------------------------------
    # Temporary rendering directory
    # -----------------------------------------------------

    with tempfile.TemporaryDirectory() as temp:

        temp_dir = Path(temp)


        # -------------------------------------------------
        # Prepare HTML
        # -------------------------------------------------

        html_content = (

            HTML_TEMPLATE
            .read_text(
                encoding="utf-8"
            )

            .replace(
                "{{MAPTILER_KEY}}",
                MAPTILER_KEY,
            )

        )


        html_path = (
            temp_dir
            / "flyover.html"
        )


        html_path.write_text(

            html_content,

            encoding="utf-8",

        )


        # -------------------------------------------------
        # Start Playwright
        # -------------------------------------------------

        async with async_playwright() as playwright:

            browser = await playwright.chromium.launch()

            page = await browser.new_page(

                viewport={
                    "width": 1280,
                    "height": 720,
                }

            )


            # ---------------------------------------------
            # Browser errors
            # ---------------------------------------------

            page.on(

                "pageerror",

                lambda error:
                    print(
                        f"[PAGE ERROR] {error}"
                    ),

            )


            # ---------------------------------------------
            # Open HTML
            # ---------------------------------------------

            await page.goto(

                f"file://{html_path}",

                wait_until="domcontentloaded",

            )


            # ---------------------------------------------
            # Wait for MapLibre
            # ---------------------------------------------

            await page.wait_for_function(

                "window.mapReady === true",

                timeout=30000,

            )


            # ---------------------------------------------
            # Add GPX route
            # ---------------------------------------------

            await page.evaluate(

                """
                geojson => {

                    window.setRoute(
                        geojson
                    );

                }
                """,

                route_geojson,

            )


            # ---------------------------------------------
            # Wait for initial rendering
            # ---------------------------------------------

            await page.evaluate(

                "window.waitForRender()"

            )


            # ---------------------------------------------
            # Render every video frame
            # ---------------------------------------------

            for index, camera_frame in enumerate(
                camera_frames
            ):


                # -----------------------------------------
                # Update runner position
                # -----------------------------------------

                await page.evaluate(

                    """
                    camera => {

                        window.setRunnerPosition(

                            camera.runner_lon,

                            camera.runner_lat

                        );

                    }
                    """,

                    camera_frame,

                )


                # -----------------------------------------
                # Update camera
                # -----------------------------------------

                if camera_pipeline == "legacy":
                    await page.evaluate(

                        """
                        camera => {

                            window.setCameraFrame(

                                camera.camera_lon,

                                camera.camera_lat,

                                camera.camera_altitude,

                                camera.center_lon,

                                camera.center_lat,

                                camera.center_altitude,

                                camera.bearing,

                                camera.pitch

                            );

                        }
                        """,

                        camera_frame,

                    )
                else:
                    await page.evaluate(
                        "camera => window.setPhysicalCameraFrame(camera)",
                        camera_frame,
                    )
                    renderer_diagnostics = await page.evaluate(
                        "window.getPhysicalCameraDiagnostics()"
                    )
                    _validate_physical_renderer_diagnostics(
                        renderer_diagnostics,
                    )
                    calculated = renderer_diagnostics["calculated"]
                    actual = renderer_diagnostics["actual"]
                    intended_bearing = BaseCamera.bearing_between(
                        (
                            camera_frame["camera_lat"],
                            camera_frame["camera_lon"],
                            0.0,
                        ),
                        (
                            camera_frame["target_lat"],
                            camera_frame["target_lon"],
                            0.0,
                        ),
                    )
                    renderer_calculated_pitches.append(calculated["pitch"])
                    renderer_actual_pitches.append(actual["pitch"])
                    renderer_bearing_errors.append(abs(
                        (actual["bearing"] - intended_bearing + 180.0)
                        % 360.0
                        - 180.0
                    ))
                    renderer_pitch_errors.append(abs(
                        actual["pitch"] - camera_frame["physical_pitch"]
                    ))
                    physical_diagnostics[
                        "any_renderer_pitch_clamped"
                    ] = (
                        physical_diagnostics[
                            "any_renderer_pitch_clamped"
                        ]
                        or bool(
                            renderer_diagnostics.get(
                                "flags",
                                {},
                            ).get("pitch_clamped", False)
                        )
                    )


                # -----------------------------------------
                # Wait for MapLibre rendering
                # -----------------------------------------

                await page.evaluate(

                    "window.waitForRender()"

                )


                # -----------------------------------------
                # Capture frame
                # -----------------------------------------

                await page.screenshot(

                    path=str(

                        temp_dir
                        / f"frame_{index:05d}.png"

                    )

                )


            await browser.close()

        if physical_diagnostics is not None:
            physical_diagnostics.update({
                "minimum_calculated_renderer_pitch": min(
                    renderer_calculated_pitches
                ),
                "maximum_calculated_renderer_pitch": max(
                    renderer_calculated_pitches
                ),
                "minimum_actual_renderer_pitch": min(
                    renderer_actual_pitches
                ),
                "maximum_actual_renderer_pitch": max(
                    renderer_actual_pitches
                ),
                "maximum_intended_actual_bearing_error": max(
                    renderer_bearing_errors,
                    default=0.0,
                ),
                "maximum_intended_actual_pitch_error": max(
                    renderer_pitch_errors,
                    default=0.0,
                ),
            })


        # -------------------------------------------------
        # Encode MP4
        # -------------------------------------------------

        output_path.parent.mkdir(

            parents=True,

            exist_ok=True,

        )


        subprocess.run(

            [

                "ffmpeg",

                "-y",

                "-framerate",

                str(fps),

                "-i",

                str(

                    temp_dir
                    / "frame_%05d.png"

                ),

                "-c:v",

                "libx264",

                "-pix_fmt",

                "yuv420p",

                str(output_path),

            ],

            check=True,

        )

    return physical_diagnostics, cinematic_diagnostics


# ---------------------------------------------------------
# Worker entry point
# ---------------------------------------------------------

def run(payload: dict) -> dict:

    input_data = payload["input"]


    options = get_options(

        payload.get(
            "options",
            {},
        )

    )

    # -----------------------------------------------------
    # GPX input
    # -----------------------------------------------------

    gpx_path = Path(

        input_data["path"]

    )


    if not gpx_path.exists():

        raise FileNotFoundError(

            f"GPX file not found: "
            f"{gpx_path}"

        )


    # -----------------------------------------------------
    # Output filename
    # -----------------------------------------------------

    original_filename = input_data.get(

        "filename",

        gpx_path.name,

    )


    output_filename = (

        Path(
            original_filename
        ).stem

        + "_flyover.mp4"

    )


    output_path = (

        Path(
            payload["output_dir"]
        )

        / output_filename

    )


    # -----------------------------------------------------
    # Render
    # -----------------------------------------------------

    physical_diagnostics, cinematic_diagnostics = asyncio.run(

        render_video(

            gpx_path,

            output_path,

            options,

        )

    )


    # -----------------------------------------------------
    # Result
    # -----------------------------------------------------

    result = {

        "filename":
            output_filename,

        "camera_mode":
            options["camera_mode"],

        "duration":
            options["duration"],

        "fps":
            options["fps"],

        "route_points":
            len(
                load_gpx_points(
                    gpx_path
                )
            ),

        "camera":
            options["camera"],

    }

    if physical_diagnostics is not None:
        result["physical_diagnostics"] = physical_diagnostics

    if cinematic_diagnostics is not None:
        result["cinematic_diagnostics"] = cinematic_diagnostics

    return result
