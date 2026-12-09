
import math

from pid_controller import PIDController

class WallFollower:

    def __init__(
        self,
        desired_distance=0.8,
        forward_speed=0.15,
        kp=1.5,
        ki=0.1,
        kd=0.5
    ):

        self.desired_distance = desired_distance
        self.forward_speed = forward_speed

        self.controller = PIDController(
            kp=kp,
            ki=ki,
            kd=kd,
            integral_limit=1.0,
            output_limit=0.8,
            alpha=0.8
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

    def decide(self, lidar, dt):

        right_distance = self.get_right_distance(
            lidar
        )

        if right_distance is None:

            self.controller.reset()

            return 0.0, 0.0, "WALL_UNKNOWN"

        omega = self.controller.compute(
            setpoint=self.desired_distance,
            measurement=right_distance,
            dt=dt
        )

        return (
            self.forward_speed,
            omega,
            "FOLLOW_WALL"
        )

    def reset(self):
        self.controller.reset()