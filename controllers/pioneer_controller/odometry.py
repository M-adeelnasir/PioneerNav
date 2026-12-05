
import math


class Odometry:

    def __init__(
        self,
        wheel_separation=0.33,
        initial_x=0.0,
        initial_y=0.0,
        initial_theta=0.0
    ):

        self.L = wheel_separation

        # Initial robot pose
        self.x = initial_x
        self.y = initial_y
        self.theta = initial_theta

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def update(
        self,
        distance_left,
        distance_right
    ):

        # Step 1: Robot center displacement
        delta_s = (
            distance_right + distance_left
        ) / 2.0

        # Step 2: Change in orientation
        delta_theta = (
            distance_right - distance_left
        ) / self.L

        # Step 3: Calculate midpoint orientation
        theta_mid = self.theta + delta_theta / 2.0

        # Step 4: Update position
        self.x += delta_s * math.cos(theta_mid)
        self.y += delta_s * math.sin(theta_mid)

        # Step 5: Update orientation
        self.theta = self.normalize_angle(
            self.theta + delta_theta
        )

        return self.get_pose()

    def get_pose(self):

        return self.x, self.y, self.theta

    def reset(
        self,
        x=0.0,
        y=0.0,
        theta=0.0
    ):

        self.x = x
        self.y = y
        self.theta = self.normalize_angle(theta)
