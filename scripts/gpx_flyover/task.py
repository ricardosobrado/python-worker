import asyncio
import os
import subprocess
import tempfile
from pathlib import Path

import gpxpy
import numpy as np
from playwright.async_api import async_playwright

from cameras import create_camera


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

    camera_mode = camera.get(
        "mode",
        "chase",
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

        "camera": camera,

        "camera_mode": camera_mode,

        "fps": fps,

        "duration": duration,

    }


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


    # -----------------------------------------------------
    # Resample GPX
    #
    # We create one GPX point per video frame.
    # -----------------------------------------------------

    points = resample_points(
        raw_points,
        frame_count,
    )


    # -----------------------------------------------------
    # Create camera
    #
    # The renderer does not know how the camera works.
    #
    # This is the important v0.4 architectural change.
    # -----------------------------------------------------

    camera = create_camera(
        camera_mode,
        camera_options,
    )


    # -----------------------------------------------------
    # Build camera path
    # -----------------------------------------------------

    camera_frames = camera.build_path(
        points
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

    asyncio.run(

        render_video(

            gpx_path,

            output_path,

            options,

        )

    )


    # -----------------------------------------------------
    # Result
    # -----------------------------------------------------

    return {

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
