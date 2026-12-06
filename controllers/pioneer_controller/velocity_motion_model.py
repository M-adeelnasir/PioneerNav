
import math


class VelocityMotionModel:

    @staticmethod
    def normalize_angle(angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def predict(
        self,
        previous_pose,
        linear_velocity,
        angular_velocity,
        dt
    ):

        if dt < 0:
            raise ValueError("Time cannot be negative")

        x, y, theta = previous_pose

        v = linear_velocity
        omega = angular_velocity

        delta_theta = omega * dt

        new_theta = theta + delta_theta

        # Case 1: Straight or nearly straight movement
        if abs(delta_theta) < 1e-8:

            theta_mid = theta + delta_theta / 2

            new_x = x + v * dt * math.cos(theta_mid)
            new_y = y + v * dt * math.sin(theta_mid)

        # Case 2: Circular-arc movement
        else:

            radius = v / omega

            new_x = (
                x
                - radius * math.sin(theta)
                + radius * math.sin(new_theta)
            )

            new_y = (
                y
                + radius * math.cos(theta)
                - radius * math.cos(new_theta)
            )

        new_theta = self.normalize_angle(new_theta)

        return new_x, new_y, new_theta
