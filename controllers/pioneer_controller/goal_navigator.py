
import math


class GoalNavigator:

    def __init__(
        self,
        goal_x,
        goal_y,
        kv=0.5,
        k_theta=1.5,
        max_linear_speed=0.3,
        max_angular_speed=0.8,
        goal_tolerance=0.1,
        heading_tolerance=15.0
    ):

        self.goal_x = goal_x
        self.goal_y = goal_y

        self.kv = kv
        self.k_theta = k_theta

        self.max_linear_speed = max_linear_speed
        self.max_angular_speed = max_angular_speed

        self.goal_tolerance = goal_tolerance

        self.heading_tolerance = math.radians(
            heading_tolerance
        )

    @staticmethod
    def normalize_angle(angle):

        return (
            (angle + math.pi)
            % (2 * math.pi)
            - math.pi
        )

    def set_goal(self, goal_x, goal_y):

        self.goal_x = goal_x
        self.goal_y = goal_y

    def calculate_errors(self, x, y, theta):

        dx = self.goal_x - x
        dy = self.goal_y - y

        distance = math.hypot(dx, dy)

        if distance <= self.goal_tolerance:
            return distance, 0.0

        desired_heading = math.atan2(dy, dx)

        heading_error = self.normalize_angle(
            desired_heading - theta
        )

        return distance, heading_error

    def decide(self, x, y, theta):

        # 1. Calculate navigation errors
        distance, heading_error = (
            self.calculate_errors(x, y, theta)
        )

        # 2. Check if goal is reached
        if distance <= self.goal_tolerance:

            return 0.0, 0.0, "GOAL_REACHED"

        # 3. Calculate angular velocity
        omega = self.k_theta * heading_error

        # 4. Limit angular velocity
        omega = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, omega)
        )

        # 5. Rotate first if not aligned
        if abs(heading_error) > self.heading_tolerance:

            return 0.0, omega, "ROTATE_TO_GOAL"

        # 6. Calculate linear velocity
        v = self.kv * distance

        # 7. Limit linear velocity
        v = min(v, self.max_linear_speed)

        # 8. Return final command
        return v, omega, "MOVE_TO_GOAL"
