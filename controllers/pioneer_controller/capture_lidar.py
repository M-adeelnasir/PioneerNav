
import csv
import math

from pathlib import Path
from controller import Robot

from robot_control import RobotControl
from lidar_sensor import LidarSensor


def capture_scan():

    robot = Robot()

    timestep = int(robot.getBasicTimeStep())

    control = RobotControl(robot)
    control.stop()

    lidar = LidarSensor(robot, timestep)

    lidar.print_info()

    # Allow sensors to initialize
    while robot.step(timestep) != -1:

        if robot.getTime() < 1.0:
            continue

        ranges = lidar.get_ranges()

        if not ranges:
            continue

        print("\n===== SCAN DATA =====")

        print("Total measurements:", len(ranges))

        print("First 10 measurements:")
        print(ranges[:10])

        print(
            "Closest obstacle:",
            lidar.get_closest_obstacle(),
            "m"
        )

        # Create data directory
        project_root = Path(__file__).resolve().parents[2]

        data_directory = project_root / "data"

        data_directory.mkdir(
            parents=True,
            exist_ok=True
        )

        file_path = data_directory / "lidar_scan.csv"

        # Save measurements
        with file_path.open(
            "w",
            newline="",
            encoding="utf-8"
        ) as file:

            writer = csv.writer(file)

            writer.writerow([
                "index",
                "angle",
                "range"
            ])

            for i, distance in enumerate(ranges):

                # Approximate angle at each bin center
                angle = (
                    lidar.fov / 2
                    - (i + 0.5) * lidar.fov / len(ranges)
                )

                writer.writerow([
                    i,
                    angle,
                    distance if lidar.is_valid(distance)
                    else math.inf
                ])

        print("Scan saved to:", file_path)

        return
