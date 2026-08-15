from typing import Any

from .base import BaseCamera


class WideCamera(BaseCamera):
    """
    Wide cinematic camera.

    Follows behind the runner from a greater distance
    and altitude than ChaseCamera, providing a wider
    view of the surrounding environment.
    """

    DEFAULT_CAMERA_HEIGHT = 220
    DEFAULT_CAMERA_DISTANCE = 400
    DEFAULT_LOOK_AHEAD = 250
    DEFAULT_CENTER_LOOK_AHEAD_RATIO = 0.80
    DEFAULT_MINIMUM_TURN_CENTER_LOOK_AHEAD_RATIO = 0.55
    DEFAULT_TURN_START_DEGREES = 20
    DEFAULT_FULL_TURN_DEGREES = 90
    DEFAULT_TURN_MEASUREMENT_WINDOW = 2
    DEFAULT_PITCH = 55

    DEFAULT_POSITION_SMOOTHING = 0.08
    DEFAULT_BEARING_SMOOTHING = 0.06
    DEFAULT_HEIGHT_SMOOTHING = 0.08

    def __init__(self, options: dict[str, Any]):
        super().__init__(options)

        self.camera_height = float(
            options.get(
                "height",
                self.DEFAULT_CAMERA_HEIGHT,
            )
        )

        self.camera_distance = float(
            options.get(
                "distance",
                self.DEFAULT_CAMERA_DISTANCE,
            )
        )

        self.look_ahead = float(
            options.get(
                "look_ahead",
                self.DEFAULT_LOOK_AHEAD,
            )
        )

        self.center_look_ahead_ratio = float(
            options.get(
                "center_look_ahead_ratio",
                self.DEFAULT_CENTER_LOOK_AHEAD_RATIO,
            )
        )

        self.pitch = float(
            options.get(
                "pitch",
                self.DEFAULT_PITCH,
            )
        )

        self.position_smoothing = float(
            options.get(
                "position_smoothing",
                self.DEFAULT_POSITION_SMOOTHING,
            )
        )

        self.bearing_smoothing = float(
            options.get(
                "bearing_smoothing",
                self.DEFAULT_BEARING_SMOOTHING,
            )
        )

        self.height_smoothing = float(
            options.get(
                "height_smoothing",
                self.DEFAULT_HEIGHT_SMOOTHING,
            )
        )

    def calculate_turn_strength(
        self,
        points,
        index,
    ):
        window = self.DEFAULT_TURN_MEASUREMENT_WINDOW

        if (
            index < window
            or index + window >= len(points)
        ):
            return 0.0

        incoming_bearing = self.bearing_between(
            points[index - window],
            points[index],
        )

        outgoing_bearing = self.bearing_between(
            points[index],
            points[index + window],
        )

        angular_difference = (
            outgoing_bearing
            - incoming_bearing
            + 180
        ) % 360 - 180

        return abs(angular_difference)

    def calculate_effective_center_look_ahead_ratio(
        self,
        turn_strength,
    ):
        if turn_strength <= self.DEFAULT_TURN_START_DEGREES:
            return self.center_look_ahead_ratio

        if turn_strength >= self.DEFAULT_FULL_TURN_DEGREES:
            return self.DEFAULT_MINIMUM_TURN_CENTER_LOOK_AHEAD_RATIO

        turn_progress = (
            (
                turn_strength
                - self.DEFAULT_TURN_START_DEGREES
            )
            /
            (
                self.DEFAULT_FULL_TURN_DEGREES
                - self.DEFAULT_TURN_START_DEGREES
            )
        )

        ratio = (
            self.center_look_ahead_ratio
            - turn_progress
            * (
                self.center_look_ahead_ratio
                - self.DEFAULT_MINIMUM_TURN_CENTER_LOOK_AHEAD_RATIO
            )
        )

        return max(
            self.DEFAULT_MINIMUM_TURN_CENTER_LOOK_AHEAD_RATIO,
            min(
                self.center_look_ahead_ratio,
                ratio,
            ),
        )

    def build_path(
        self,
        points,
    ):

        if len(points) < 2:

            raise ValueError(
                "At least two GPX points "
                "are required."
            )

        camera_frames = []

        smoothed_lat = None
        smoothed_lon = None
        smoothed_altitude = None
        smoothed_bearing = None

        # -------------------------------------------------
        # Estimate GPX spacing
        # -------------------------------------------------

        average_segment_distance = 8.0

        sample_count = min(
            len(points) - 1,
            100,
        )

        if sample_count > 0:

            distances = []

            for i in range(sample_count):

                distances.append(
                    self.distance_between(
                        points[i],
                        points[i + 1],
                    )
                )

            if distances:

                average_segment_distance = max(
                    1.0,
                    sum(distances)
                    / len(distances),
                )

        # -------------------------------------------------
        # Convert look-ahead distance into points
        # -------------------------------------------------

        look_ahead_points = max(
            1,
            int(
                self.look_ahead
                / average_segment_distance
            ),
        )

        # -------------------------------------------------
        # Build frames
        # -------------------------------------------------

        for index, point in enumerate(points):

            lat = point[0]
            lon = point[1]
            elevation = point[2]

            # ---------------------------------------------
            # Direction of travel
            # ---------------------------------------------

            previous_index = max(
                0,
                index - 2,
            )

            next_index = min(
                len(points) - 1,
                index + 2,
            )

            travel_bearing = (
                self.bearing_between(
                    points[previous_index],
                    points[next_index],
                )
            )

            # ---------------------------------------------
            # Smooth bearing
            # ---------------------------------------------

            smoothed_bearing = (
                self.smooth_angle(
                    smoothed_bearing,
                    travel_bearing,
                    self.bearing_smoothing,
                )
            )

            # ---------------------------------------------
            # Camera behind runner
            # ---------------------------------------------

            camera_lat, camera_lon = (
                self.offset_point(
                    lat,
                    lon,
                    (
                        smoothed_bearing
                        + 180
                    ) % 360,
                    self.camera_distance,
                )
            )

            # ---------------------------------------------
            # Smooth camera position
            # ---------------------------------------------

            smoothed_lat = (
                self.smooth_value(
                    smoothed_lat,
                    camera_lat,
                    self.position_smoothing,
                )
            )

            smoothed_lon = (
                self.smooth_value(
                    smoothed_lon,
                    camera_lon,
                    self.position_smoothing,
                )
            )

            # ---------------------------------------------
            # Camera altitude
            # ---------------------------------------------

            desired_altitude = (
                elevation
                + self.camera_height
            )

            smoothed_altitude = (
                self.smooth_value(
                    smoothed_altitude,
                    desired_altitude,
                    self.height_smoothing,
                )
            )

            # ---------------------------------------------
            # Look ahead
            # ---------------------------------------------

            target = (
                self.get_look_ahead_point(
                    points,
                    index,
                    look_ahead_points,
                )
            )

            target_lat = target[0]
            target_lon = target[1]
            target_elevation = target[2]

            # ---------------------------------------------
            # Map center farther ahead
            # ---------------------------------------------

            turn_strength = self.calculate_turn_strength(
                points,
                index,
            )

            center_look_ahead_ratio = (
                self.calculate_effective_center_look_ahead_ratio(
                    turn_strength
                )
            )

            center_look_ahead_points = max(
                1,
                int(
                    look_ahead_points
                    * center_look_ahead_ratio
                ),
            )

            center_point = (
                self.get_look_ahead_point(
                    points,
                    index,
                    center_look_ahead_points,
                )
            )

            center_lat = center_point[0]
            center_lon = center_point[1]
            center_elevation = center_point[2]

            # ---------------------------------------------
            # Camera frame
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
                    smoothed_bearing,

                "pitch":
                    self.pitch,

            })

        return camera_frames
