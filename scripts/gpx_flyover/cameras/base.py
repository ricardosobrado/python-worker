import math
from abc import ABC, abstractmethod
from typing import Any


class BaseCamera(ABC):

    def __init__(
        self,
        options: dict[str, Any],
    ):
        self.options = options

    # =====================================================
    # Geographic helpers
    # =====================================================

    @staticmethod
    def bearing_between(
        point1,
        point2,
    ):
        """
        Calculate the bearing from point1 to point2.

        Points are:
            (latitude, longitude, elevation)
        """

        lat1 = math.radians(
            point1[0]
        )

        lon1 = math.radians(
            point1[1]
        )

        lat2 = math.radians(
            point2[0]
        )

        lon2 = math.radians(
            point2[1]
        )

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

    @staticmethod
    def offset_point(
        lat,
        lon,
        bearing_deg,
        distance_m,
    ):
        """
        Return a point offset from a geographic position.

        bearing_deg:
            Direction in degrees.

        distance_m:
            Distance in meters.
        """

        earth_radius = 6371000

        bearing = math.radians(
            bearing_deg
        )

        lat1 = math.radians(
            lat
        )

        lon1 = math.radians(
            lon
        )

        angular_distance = (
            distance_m
            / earth_radius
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
            math.degrees(lon2),
        )

    @staticmethod
    def distance_between(
        point1,
        point2,
    ):
        """
        Calculate the distance between two geographic
        points in meters.
        """

        lat1 = math.radians(
            point1[0]
        )

        lat2 = math.radians(
            point2[0]
        )

        dlat = math.radians(
            point2[0]
            - point1[0]
        )

        dlon = math.radians(
            point2[1]
            - point1[1]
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
                math.sqrt(1 - a),
            )

        )

        return 6371000 * c

    # =====================================================
    # Smoothing helpers
    # =====================================================

    @staticmethod
    def smooth_value(
        previous,
        current,
        factor,
    ):
        """
        Smooth a numeric value using exponential
        interpolation.
        """

        if previous is None:
            return current

        return (
            previous
            +
            factor
            * (current - previous)
        )

    @staticmethod
    def smooth_angle(
        previous,
        current,
        factor,
    ):
        """
        Smooth an angle while correctly handling
        the 0/360 degree boundary.
        """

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

    # =====================================================
    # Route helpers
    # =====================================================

    @staticmethod
    def get_look_ahead_point(
        points,
        index,
        look_ahead_points,
    ):
        """
        Return a point a specified number of samples
        ahead in the route.
        """

        target_index = min(
            index + look_ahead_points,
            len(points) - 1,
        )

        return points[target_index]

    # =====================================================
    # Camera contract
    # =====================================================

    @abstractmethod
    def build_path(
        self,
        points: list[tuple[float, float, float]],
    ) -> list[dict[str, float]]:
        """
        Build one camera frame for each route point.

        Every camera implementation must return frames
        using the same structure.

        Expected frame fields include:

            camera_lat
            camera_lon
            camera_altitude

            center_lat
            center_lon
            center_altitude

            target_lat
            target_lon
            target_altitude

            runner_lat
            runner_lon
            runner_altitude

            bearing
            pitch
        """

        raise NotImplementedError
