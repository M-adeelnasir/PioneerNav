
import math

from controller import Lidar


class LidarSensor:

    def __init__(self, robot, timestep):

        self.lidar = None

        # Automatically discover the LiDAR device
        for i in range(robot.getNumberOfDevices()):

            device = robot.getDeviceByIndex(i)

            if isinstance(device, Lidar):
                self.lidar = device
                break

        if self.lidar is None:
            raise RuntimeError("No LiDAR device found")

        self.lidar.enable(timestep)

        # Read sensor specifications
        self.resolution = (
            self.lidar.getHorizontalResolution()
        )

        self.fov = self.lidar.getFov()

        self.min_range = self.lidar.getMinRange()
        self.max_range = self.lidar.getMaxRange()

        self.layers = self.lidar.getNumberOfLayers()

    def print_info(self):

        print("\n===== LIDAR INFORMATION =====")

        print("Name:", self.lidar.getName())
        print("Resolution:", self.resolution)
        print("FOV:", math.degrees(self.fov), "degrees")
        print("Minimum range:", self.min_range, "m")
        print("Maximum range:", self.max_range, "m")
        print("Number of layers:", self.layers)

    def get_ranges(self):

        # Read the middle scanning layer
        layer = self.layers // 2

        ranges = self.lidar.getLayerRangeImage(layer)

        if ranges is None:
            return []

        return list(ranges)

    def is_valid(self, distance):

        return (
            math.isfinite(distance)
            and self.min_range <= distance <= self.max_range
        )

    def get_closest_obstacle(self):

        ranges = self.get_ranges()

        valid_ranges = [
            distance
            for distance in ranges
            if self.is_valid(distance)
        ]

        return min(valid_ranges, default=math.inf)
