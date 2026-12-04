
class RobotControl:

    def __init__(self, robot):

        self.robot = robot

        self.left_motor = robot.getDevice("left wheel")
        self.right_motor = robot.getDevice("right wheel")

        # Enable velocity control mode
        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))

        # Read motor speed limits
        self.max_speed = min(
            self.left_motor.getMaxVelocity(),
            self.right_motor.getMaxVelocity()
        )

        self.stop()

    def set_wheel_speeds(self, left_speed, right_speed):

        # Keep velocities within motor limits
        left_speed = max(
            -self.max_speed,
            min(self.max_speed, left_speed)
        )

        right_speed = max(
            -self.max_speed,
            min(self.max_speed, right_speed)
        )

        self.left_motor.setVelocity(left_speed)
        self.right_motor.setVelocity(right_speed)

    def move_forward(self, speed=2.0):

        self.set_wheel_speeds(speed, speed)

    def move_backward(self, speed=2.0):

        self.set_wheel_speeds(-speed, -speed)

    def rotate_left(self, speed=2.0):

        self.set_wheel_speeds(-speed, speed)

    def rotate_right(self, speed=2.0):

        self.set_wheel_speeds(speed, -speed)

    def stop(self):

        self.set_wheel_speeds(0.0, 0.0)
