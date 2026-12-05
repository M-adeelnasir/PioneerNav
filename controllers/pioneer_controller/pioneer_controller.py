
import math

from controller import Robot
from robot_control import RobotControl
from wheel_encoders import WheelEncoders
from odometry import Odometry
from trajectory_logger import TrajectoryLogger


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

logger = TrajectoryLogger()

previous_state = None

try:

    # Wait for the first encoder measurement
    if robot.step(timestep) != -1:

        encoders.update()

        start_time = robot.getTime()
        last_log = start_time

        logger.log(0.0, *odometry.get_pose())

        control.set_velocity(0.2, 0.0)

        while robot.step(timestep) != -1:

            now = robot.getTime()
            elapsed = now - start_time

            # 1. Read wheel displacements
            distance_left, distance_right = (
                encoders.update()
            )

            # 2. Estimate current robot pose
            x, y, theta = odometry.update(
                distance_left,
                distance_right
            )

            # 3. Record the estimated pose
            logger.log(
                elapsed,
                x,
                y,
                theta
            )

            # 4. Control robot movement
            if elapsed < 2.0:

                state = "FORWARD"
                control.set_velocity(0.2, 0.0)

            elif elapsed < 6.0:

                state = "CURVED_MOVEMENT"
                control.set_velocity(0.2, 0.5)

            elif elapsed < 8.0:

                state = "FORWARD"
                control.set_velocity(0.2, 0.0)

            else:

                state = "STOPPED"
                control.stop()

            # Log state changes
            if state != previous_state:

                print(f"State: {state}")

                previous_state = state

            # Display pose every 0.5 seconds
            if now - last_log >= 0.5:

                print(
                    f"Time: {elapsed:.2f}s | "
                    f"X: {x:.4f}m | "
                    f"Y: {y:.4f}m | "
                    f"Theta: {math.degrees(theta):.2f} deg"
                )

                last_log = now

            # Allow the robot to settle after stopping
            if elapsed >= 10.0:

                print("Trajectory recording completed")
                break

finally:

    logger.close()
    print("Trajectory saved:", logger.file_path)
