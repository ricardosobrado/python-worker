import asyncio
import math
import os
import subprocess
import tempfile
from pathlib import Path

import gpxpy
import numpy as np
from playwright.async_api import async_playwright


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

# v0.3.2 camera
DEFAULT_CAMERA_HEIGHT = 110
DEFAULT_CAMERA_DISTANCE = 175
DEFAULT_LOOK_AHEAD = 110

DEFAULT_POSITION_SMOOTHING = 0.10
DEFAULT_BEARING_SMOOTHING = 0.08
DEFAULT_HEIGHT_SMOOTHING = 0.10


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

                    "coordinates": coordinates

                }

            }

        ]

    }


# ---------------------------------------------------------
# Geographic helpers
# ---------------------------------------------------------

def bearing_between(point1, point2):

    lat1 = math.radians(point1[0])
    lon1 = math.radians(point1[1])

    lat2 = math.radians(point2[0])
    lon2 = math.radians(point2[1])

    dlon = lon2 - lon1

    x = (
        math.sin(dlon)
        * math.cos(lat2)
    )

    y = (
        math.cos(lat1)
        * math.sin(lat2)
        -
        math.sin(lat1)
        * math.cos(lat2)
        * math.cos(dlon)
    )

    return (
        math.degrees(
            math.atan2(x, y)
        )
        + 360
    ) % 360


def offset_point(
    lat,
    lon,
    bearing_deg,
    distance_m,
):

    earth_radius = 6371000

    bearing = math.radians(
        bearing_deg
    )

    lat1 = math.radians(lat)
    lon1 = math.radians(lon)

    angular_distance = (
        distance_m / earth_radius
    )

    lat2 = math.asin(

        math.sin(lat1)
        * math.cos(
            angular_distance
        )

        +

        math.cos(lat1)
        * math.sin(
            angular_distance
        )
        * math.cos(bearing)

    )

    lon2 = (

        lon1

        +

        math.atan2(

            math.sin(bearing)
            * math.sin(
                angular_distance
            )
            * math.cos(lat1),

            math.cos(
                angular_distance
            )
            -
            math.sin(lat1)
            * math.sin(lat2)

        )

    )

    return (

        math.degrees(lat2),

        math.degrees(lon2)

    )


def distance_between(
    point1,
    point2,
):

    lat1 = math.radians(point1[0])

    lat2 = math.radians(point2[0])

    dlat = math.radians(
        point2[0] - point1[0]
    )

    dlon = math.radians(
        point2[1] - point1[1]
    )

    a = (

        math.sin(dlat / 2) ** 2

        +

        math.cos(lat1)
        * math.cos(lat2)
        * math.sin(dlon / 2) ** 2

    )

    c = (

        2

        * math.atan2(

            math.sqrt(a),

            math.sqrt(1 - a)

        )

    )

    return 6371000 * c


# ---------------------------------------------------------
# Smoothing
# ---------------------------------------------------------

def smooth_value(
    previous,
    current,
    factor,
):

    if previous is None:

        return current

    return (

        previous

        +

        factor
        * (current - previous)

    )


def smooth_angle(
    previous,
    current,
    factor,
):

    if previous is None:

        return current

    difference = (

        current
        - previous
        + 180

    ) % 360 - 180

    return (

        previous
        +
        factor * difference

    ) % 360


# ---------------------------------------------------------
# Resample GPX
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

        count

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
        ]

    )

    lons = np.interp(

        indexes,

        source_indexes,

        [
            point[1]
            for point in points
        ]

    )

    elevations = np.interp(

        indexes,

        source_indexes,

        [
            point[2]
            for point in points
        ]

    )

    return list(

        zip(

            lats,

            lons,

            elevations

        )

    )


# ---------------------------------------------------------
# Look ahead
# ---------------------------------------------------------

def get_look_ahead_point(
    points,
    index,
    look_ahead_points,
):

    target_index = min(

        index
        + look_ahead_points,

        len(points) - 1

    )

    return points[target_index]


# ---------------------------------------------------------
# Options
# ---------------------------------------------------------

def get_options(options: dict):

    camera = options.get(
        "camera",
        {}
    )

    video = options.get(
        "video",
        {}
    )

    camera_mode = camera.get(
        "mode",
        "chase"
    )

    if camera_mode != "chase":

        raise ValueError(

            f"Camera mode '{camera_mode}' "
            f"is not implemented yet. "
            f"Currently supported: chase."

        )

    fps = int(

        video.get(

            "fps",

            DEFAULT_FPS

        )

    )

    duration = float(

        video.get(

            "duration",

            DEFAULT_DURATION_SECONDS

        )

    )

    camera_height = float(

        camera.get(

            "height",

            DEFAULT_CAMERA_HEIGHT

        )

    )

    camera_distance = float(

        camera.get(

            "distance",

            DEFAULT_CAMERA_DISTANCE

        )

    )

    look_ahead = float(

        camera.get(

            "look_ahead",

            DEFAULT_LOOK_AHEAD

        )

    )

    position_smoothing = float(

        camera.get(

            "position_smoothing",

            DEFAULT_POSITION_SMOOTHING

        )

    )

    bearing_smoothing = float(

        camera.get(

            "bearing_smoothing",

            DEFAULT_BEARING_SMOOTHING

        )

    )

    height_smoothing = float(

        camera.get(

            "height_smoothing",

            DEFAULT_HEIGHT_SMOOTHING

        )

    )

    return {

        "fps":
            fps,

        "duration":
            duration,

        "camera_height":
            camera_height,

        "camera_distance":
            camera_distance,

        "look_ahead":
            look_ahead,

        "position_smoothing":
            position_smoothing,

        "bearing_smoothing":
            bearing_smoothing,

        "height_smoothing":
            height_smoothing,

    }


# ---------------------------------------------------------
# Camera path
# ---------------------------------------------------------

def build_camera_path(
    points,
    options,
):

    camera_distance = (
        options["camera_distance"]
    )

    camera_height = (
        options["camera_height"]
    )

    look_ahead_distance = (
        options["look_ahead"]
    )

    position_smoothing = (
        options["position_smoothing"]
    )

    bearing_smoothing = (
        options["bearing_smoothing"]
    )

    height_smoothing = (
        options["height_smoothing"]
    )

    camera_frames = []

    smoothed_lat = None

    smoothed_lon = None

    smoothed_altitude = None

    smoothed_bearing = None


    # -----------------------------------------------------
    # Estimate GPX spacing
    # -----------------------------------------------------

    average_segment_distance = 8.0

    if len(points) > 1:

        sample_count = min(

            len(points) - 1,

            100

        )

        distances = []

        for i in range(sample_count):

            distances.append(

                distance_between(

                    points[i],

                    points[i + 1]

                )

            )

        if distances:

            average_segment_distance = max(

                1.0,

                sum(distances)
                / len(distances)

            )


    # -----------------------------------------------------
    # Convert look-ahead distance to point count
    # -----------------------------------------------------

    look_ahead_points = max(

        1,

        int(

            look_ahead_distance
            / average_segment_distance

        )

    )


    # -----------------------------------------------------
    # Build camera frames
    # -----------------------------------------------------

    for index, point in enumerate(points):

        lat = point[0]

        lon = point[1]

        elevation = point[2]


        # ---------------------------------------------
        # Direction of travel
        # ---------------------------------------------

        previous_index = max(

            0,

            index - 2

        )

        next_index = min(

            len(points) - 1,

            index + 2

        )

        travel_bearing = bearing_between(

            points[previous_index],

            points[next_index]

        )


        # ---------------------------------------------
        # Smooth bearing
        # ---------------------------------------------

        smoothed_bearing = smooth_angle(

            smoothed_bearing,

            travel_bearing,

            bearing_smoothing

        )


        # ---------------------------------------------
        # Camera behind runner
        # ---------------------------------------------

        camera_lat, camera_lon = offset_point(

            lat,

            lon,

            (smoothed_bearing + 180) % 360,

            camera_distance

        )


        # ---------------------------------------------
        # Smooth camera position
        # ---------------------------------------------

        smoothed_lat = smooth_value(

            smoothed_lat,

            camera_lat,

            position_smoothing

        )

        smoothed_lon = smooth_value(

            smoothed_lon,

            camera_lon,

            position_smoothing

        )


        # ---------------------------------------------
        # Camera altitude
        # ---------------------------------------------

        desired_altitude = (

            elevation

            +

            camera_height

        )

        smoothed_altitude = smooth_value(

            smoothed_altitude,

            desired_altitude,

            height_smoothing

        )


        # ---------------------------------------------
        # Future target
        # ---------------------------------------------

        target = get_look_ahead_point(

            points,

            index,

            look_ahead_points

        )

        target_lat = target[0]

        target_lon = target[1]

        target_elevation = target[2]


        # ---------------------------------------------
        # Map center ahead of runner
        # ---------------------------------------------

        center_look_ahead_points = max(

            1,

            int(
                look_ahead_points
                * 0.65
            )

        )

        center_point = get_look_ahead_point(

            points,

            index,

            center_look_ahead_points

        )

        center_lat = center_point[0]

        center_lon = center_point[1]

        center_elevation = center_point[2]


        # ---------------------------------------------
        # Store camera frame
        # ---------------------------------------------

        camera_frames.append({

            "camera_lat":
                smoothed_lat,

            "camera_lon":
                smoothed_lon,

            "camera_altitude":
                smoothed_altitude,

            "center_lat":
                center_lat,

            "center_lon":
                center_lon,

            "center_altitude":
                center_elevation,

            "target_lat":
                target_lat,

            "target_lon":
                target_lon,

            "target_altitude":
                target_elevation + 10,

            "runner_lat":
                lat,

            "runner_lon":
                lon,

            "runner_altitude":
                elevation,

            "bearing":
                smoothed_bearing

        })


    return camera_frames


# ---------------------------------------------------------
# Render
# ---------------------------------------------------------

async def render_video(
    gpx_path: Path,
    output_path: Path,
    options: dict,
):

    fps = options["fps"]

    duration = options["duration"]


    # -----------------------------------------------------
    # Load GPX
    # -----------------------------------------------------

    raw_points = load_gpx_points(

        gpx_path

    )


    # -----------------------------------------------------
    # Route GeoJSON
    # -----------------------------------------------------

    route_geojson = create_route_geojson(

        raw_points

    )


    # -----------------------------------------------------
    # Frame count
    # -----------------------------------------------------

    frame_count = max(

        2,

        int(

            fps * duration

        )

    )


    # -----------------------------------------------------
    # Resample GPX
    # -----------------------------------------------------

    points = resample_points(

        raw_points,

        frame_count

    )


    # -----------------------------------------------------
    # Build camera path
    # -----------------------------------------------------

    camera_frames = build_camera_path(

        points,

        options

    )


    # -----------------------------------------------------
    # Temporary directory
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

                MAPTILER_KEY

            )

        )


        html_path = (

            temp_dir
            / "flyover.html"

        )


        html_path.write_text(

            html_content,

            encoding="utf-8"

        )


        # -------------------------------------------------
        # Start Playwright
        # -------------------------------------------------

        async with async_playwright() as playwright:

            browser = await playwright.chromium.launch()

            page = await browser.new_page(

                viewport={

                    "width": 1280,

                    "height": 720

                }

            )


            page.on(

                "pageerror",

                lambda error:

                    print(

                        f"[PAGE ERROR] {error}"

                    )

            )


            # ---------------------------------------------
            # Load page
            # ---------------------------------------------

            await page.goto(

                f"file://{html_path}",

                wait_until="domcontentloaded"

            )


            # ---------------------------------------------
            # Wait for map
            # ---------------------------------------------

            await page.wait_for_function(

                "window.mapReady === true",

                timeout=30000

            )


            # ---------------------------------------------
            # Set route
            # ---------------------------------------------

            await page.evaluate(

                """

                geojson => {

                    window.setRoute(

                        geojson

                    );

                }

                """,

                route_geojson

            )


            # ---------------------------------------------
            # Initial rendering
            # ---------------------------------------------

            await page.evaluate(

                "window.waitForRender()"

            )


            # ---------------------------------------------
            # Render every frame
            # ---------------------------------------------

            for index, camera in enumerate(

                camera_frames

            ):

                # -----------------------------------------
                # Update runner marker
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

                    camera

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

                            camera.bearing

                        );

                    }

                    """,

                    camera

                )


                # -----------------------------------------
                # Wait for rendering
                # -----------------------------------------

                await page.evaluate(

                    "window.waitForRender()"

                )


                # -----------------------------------------
                # Screenshot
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

            exist_ok=True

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

                str(output_path)

            ],

            check=True

        )


# ---------------------------------------------------------
# Worker entry point
# ---------------------------------------------------------

def run(payload: dict) -> dict:

    input_data = payload["input"]


    options = get_options(

        payload.get(

            "options",

            {}

        )

    )


    # -----------------------------------------------------
    # GPX path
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

        gpx_path.name

    )


    output_filename = (

        Path(

            original_filename

        ).stem

        +

        "_flyover.mp4"

    )


    output_path = (

        Path(

            payload["output_dir"]

        )

        /

        output_filename

    )


    # -----------------------------------------------------
    # Render
    # -----------------------------------------------------

    asyncio.run(

        render_video(

            gpx_path,

            output_path,

            options

        )

    )


    # -----------------------------------------------------
    # Result
    # -----------------------------------------------------

    return {

        "filename":

            output_filename,

        "camera_mode":

            "chase",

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

        "camera": {

            "height":

                options[
                    "camera_height"
                ],

            "distance":

                options[
                    "camera_distance"
                ],

            "look_ahead":

                options[
                    "look_ahead"
                ],

            "position_smoothing":

                options[
                    "position_smoothing"
                ],

            "bearing_smoothing":

                options[
                    "bearing_smoothing"
                ],

            "height_smoothing":

                options[
                    "height_smoothing"
                ]

        }

    }
