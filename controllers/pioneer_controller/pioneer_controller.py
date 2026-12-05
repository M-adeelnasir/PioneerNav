
import math

from controller import Supervisor

from robot_control import RobotControl
from wheel_encoders import WheelEncoders
from odometry import Odometry
from ground_truth import GroundTruth
from trajectory_logger import TrajectoryLogger


robot = Supervisor()

timestep = int(robot.getBasicTimeStep())

control = RobotControl(robot)

encoders = WheelEncoders(robot, timestep)

odometry = Odometry(
    wheel_separation=0.33
)

ground_truth = GroundTruth(robot)

logger = TrajectoryLogger()

previous_state = None

try:

    # Wait for the first simulation measurement
    if robot.step(timestep) != -1:

        # Initialize both reference systems
        encoders.update()
        ground_truth.initialize()

        start_time = robot.getTime()
        last_log = start_time

        logger.log(
            0.0,
            odometry.get_pose(),
            ground_truth.get_pose()
        )

        control.set_velocity(0.2, 0.0)

        while robot.step(timestep) != -1:

            now = robot.getTime()
            elapsed = now - start_time

            # 1. Read wheel displacements
            distance_left, distance_right = (
                encoders.update()
            )

            # 2. Calculate estimated robot pose
            estimated_pose = odometry.update(
                distance_left,
                distance_right
            )

            # 3. Obtain actual simulated pose
            true_pose = ground_truth.get_pose()

            # 4. Record both measurements
            logger.log(
                elapsed,
                estimated_pose,
                true_pose
            )

            # 5. Execute movement sequence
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

            if state != previous_state:

                print(f"\nState: {state}")

                previous_state = state

            # 6. Display both poses
            if now - last_log >= 0.5:

                x, y, theta = estimated_pose

                tx, ty, tt = true_pose

                print(f"\nTime: {elapsed:.2f}s")

                print(
                    f"Odometry: "
                    f"x={x:.4f}, "
                    f"y={y:.4f}, "
                    f"theta={math.degrees(theta):.2f}"
                )

                print(
                    f"Ground truth: "
                    f"x={tx:.4f}, "
                    f"y={ty:.4f}, "
                    f"theta={math.degrees(tt):.2f}"
                )

                last_log = now

            if elapsed >= 10.0:

                print("Experiment completed")

                break

finally:

    logger.close()

    print("Trajectory saved:", logger.file_path)
