
import math

from proportional_controller import (
    ProportionalController
)


class WallFollower:

    def __init__(
        self,
        desired_distance=0.8,
        forward_speed=0.15,
        kp=1.5
    ):

        self.desired_distance = desired_distance
        self.forward_speed = forward_speed

        self.controller = ProportionalController(
            kp=kp,
            min_output=-0.8,
            max_output=0.8
        )

    def get_right_distance(self, lidar):

        ranges = lidar.get_ranges()

        if not ranges:
            return None

        best_index = None
        best_difference = math.inf

        for i, distance in enumerate(ranges):

            angle = (
                lidar.fov / 2
                - (i + 0.5) * lidar.fov / len(ranges)
            )

            angle = math.degrees(angle)

            # Find the beam closest to -90 degrees
            difference = abs(angle - (-90))

            if difference < best_difference:

                best_difference = difference
                best_index = i

        # Require a sufficiently side-facing beam
        if best_index is None or best_difference > 10:
            return None

        distance = ranges[best_index]

        if not lidar.is_valid(distance):
            return None

        return distance

    def decide(self, lidar):

        right_distance = self.get_right_distance(
            lidar
        )

        if right_distance is None:
            return 0.0, 0.0, "WALL_UNKNOWN"

        omega = self.controller.compute(
            setpoint=self.desired_distance,
            measurement=right_distance
        )

        return (
            self.forward_speed,
            omega,
            "FOLLOW_WALL"
        )
