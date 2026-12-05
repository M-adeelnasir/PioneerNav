
import math

from controller import Robot
from robot_control import RobotControl
from wheel_encoders import WheelEncoders
from odometry import Odometry


robot = Robot()

timestep = int(robot.getBasicTimeStep())

control = RobotControl(robot)

encoders = WheelEncoders(
    robot,
    timestep
)

odometry = Odometry(
    wheel_separation=0.33
)

# Wait for initial encoder measurements
if robot.step(timestep) != -1:

    encoders.update()

    start_time = robot.getTime()
    last_log = start_time

    previous_state = None

    control.set_velocity(0.2, 0.0)

    while robot.step(timestep) != -1:

        now = robot.getTime()
        elapsed = now - start_time

        # Step 1: Read wheel displacements
        distance_left, distance_right = encoders.update()

        # Step 2: Estimate robot pose
        x, y, theta = odometry.update(
            distance_left,
            distance_right
        )

        # Step 3: Control robot movement
        if elapsed < 2.0:

            state = "FORWARD"
            control.set_velocity(0.2, 0.0)

        elif elapsed < 4.0:

            state = "ROTATE_LEFT"
            control.set_velocity(0.0, 0.5)

        elif elapsed < 6.0:

            state = "FORWARD"
            control.set_velocity(0.2, 0.0)

        else:

            state = "STOPPED"
            control.stop()

        # Log state changes
        if state != previous_state:

            print(f"\nState: {state}")

            previous_state = state

        # Step 4: Log estimated pose every 0.5s
        if now - last_log >= 0.5:

            print(
                f"Time: {elapsed:.2f}s | "
                f"X: {x:.4f}m | "
                f"Y: {y:.4f}m | "
                f"Theta: {math.degrees(theta):.2f} deg"
            )

            last_log = now
