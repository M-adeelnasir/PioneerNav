
class WheelEncoders:

    def __init__(
        self,
        robot,
        timestep,
        wheel_radius=0.0975
    ):

        self.wheel_radius = wheel_radius

        self.left_encoder = robot.getDevice(
            "left wheel sensor"
        )

        self.right_encoder = robot.getDevice(
            "right wheel sensor"
        )

        # Enable position sensors
        self.left_encoder.enable(timestep)
        self.right_encoder.enable(timestep)

        # Store previous measurements
        self.previous_left = None
        self.previous_right = None

    def get_angles(self):

        left_angle = self.left_encoder.getValue()
        right_angle = self.right_encoder.getValue()

        return left_angle, right_angle

    def update(self):

        left_angle, right_angle = self.get_angles()

        # Establish the initial reference
        if self.previous_left is None:

            self.previous_left = left_angle
            self.previous_right = right_angle

            return 0.0, 0.0

        # Calculate changes in wheel angles
        delta_left = left_angle - self.previous_left
        delta_right = right_angle - self.previous_right

        # Convert wheel rotations to distances
        distance_left = self.wheel_radius * delta_left
        distance_right = self.wheel_radius * delta_right

        # Store current measurements for next iteration
        self.previous_left = left_angle
        self.previous_right = right_angle

        return distance_left, distance_right
