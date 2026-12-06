# from capture_lidar import capture_scan

# capture_scan()
# raise SystemExit


import math

from controller import Supervisor

from robot_control import RobotControl
from wheel_encoders import WheelEncoders
from odometry import Odometry
from ground_truth import GroundTruth
from trajectory_logger import TrajectoryLogger
from encoder_noise import EncoderNoise


robot = Supervisor()

timestep = int(robot.getBasicTimeStep())

control = RobotControl(robot)

encoders = WheelEncoders(robot, timestep)

ground_truth = GroundTruth(robot)


# Independent odometry instances
clean_odometry = Odometry(
    wheel_separation=0.33
)

noisy_odometry = Odometry(
    wheel_separation=0.33
)


# Configure artificial measurement noise
encoder_noise = EncoderNoise(
    wheel_radius=0.0975,
    mean=0.0,
    std_dev=0.02,
    seed=42
)


# Independent trajectory loggers
clean_logger = TrajectoryLogger(
    filename="trajectory.csv"
)

noisy_logger = TrajectoryLogger(
    filename="noisy_trajectory.csv"
)


try:

    if robot.step(timestep) != -1:

        encoders.update()

        ground_truth.initialize()

        start_time = robot.getTime()
        last_log = start_time

        true_pose = ground_truth.get_pose()

        clean_logger.log(
            0.0,
            clean_odometry.get_pose(),
            true_pose
        )

        noisy_logger.log(
            0.0,
            noisy_odometry.get_pose(),
            true_pose
        )

        control.set_velocity(0.2, 0.0)

        while robot.step(timestep) != -1:

            now = robot.getTime()
            elapsed = now - start_time

            # 1. Read original encoder measurements
            distance_left, distance_right = (
                encoders.update()
            )

            # 2. Calculate clean odometry
            clean_pose = clean_odometry.update(
                distance_left,
                distance_right
            )

            # 3. Generate noisy measurements
            noisy_left, noisy_right = (
                encoder_noise.apply(
                    distance_left,
                    distance_right
                )
            )

            # 4. Calculate noisy odometry
            noisy_pose = noisy_odometry.update(
                noisy_left,
                noisy_right
            )

            # 5. Read actual simulated pose
            true_pose = ground_truth.get_pose()

            # 6. Record synchronized measurements
            clean_logger.log(
                elapsed,
                clean_pose,
                true_pose
            )

            noisy_logger.log(
                elapsed,
                noisy_pose,
                true_pose
            )

            # 7. Execute robot movement
            if elapsed < 2.0:

                control.set_velocity(0.2, 0.0)

            elif elapsed < 6.0:

                control.set_velocity(0.2, 0.5)

            elif elapsed < 8.0:

                control.set_velocity(0.2, 0.0)

            else:

                control.stop()

            # 8. Print estimation errors
            if now - last_log >= 0.5:

                clean_error = math.hypot(
                    clean_pose[0] - true_pose[0],
                    clean_pose[1] - true_pose[1]
                )

                noisy_error = math.hypot(
                    noisy_pose[0] - true_pose[0],
                    noisy_pose[1] - true_pose[1]
                )

                print(
                    f"Time: {elapsed:.2f}s | "
                    f"Clean error: {clean_error:.4f}m | "
                    f"Noisy error: {noisy_error:.4f}m"
                )

                last_log = now

            if elapsed >= 10.0:

                print("Noise experiment completed")
                break

finally:

    clean_logger.close()
    noisy_logger.close()

    print("Both trajectories saved")
