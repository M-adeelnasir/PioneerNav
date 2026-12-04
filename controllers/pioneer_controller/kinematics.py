
class DifferentialDriveKinematics:

    def __init__(
        self,
        wheel_radius=0.0975,
        wheel_separation=0.33
    ):
        self.r = wheel_radius
        self.L = wheel_separation

    def forward_kinematics(
        self,
        left_speed,
        right_speed
    ):
        # Calculate robot linear velocity
        linear_velocity = (
            self.r * (right_speed + left_speed)
        ) / 2

        # Calculate robot angular velocity
        angular_velocity = (
            self.r * (right_speed - left_speed)
        ) / self.L

        return linear_velocity, angular_velocity

    def inverse_kinematics(
        self,
        linear_velocity,
        angular_velocity
    ):
        # Calculate left wheel angular velocity
        left_speed = (
            linear_velocity
            - angular_velocity * self.L / 2
        ) / self.r

        # Calculate right wheel angular velocity
        right_speed = (
            linear_velocity
            + angular_velocity * self.L / 2
        ) / self.r

        return left_speed, right_speed
