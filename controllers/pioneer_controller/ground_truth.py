
import math


class GroundTruth:

    def __init__(self, supervisor):

        self.robot_node = supervisor.getSelf()

        # Store the initial world pose
        self.initial_pose = None

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def get_world_pose(self):

        # Actual position in the Webots world
        position = self.robot_node.getPosition()

        x = position[0]
        y = position[1]

        # Actual orientation as a rotation matrix
        orientation = self.robot_node.getOrientation()

        # Extract heading around the Z-axis
        theta = math.atan2(
            orientation[3],
            orientation[0]
        )

        return x, y, theta

    def initialize(self):

        # Capture initial position and orientation
        self.initial_pose = self.get_world_pose()

    def get_pose(self):

        if self.initial_pose is None:

            raise RuntimeError(
                "Ground truth must be initialized"
            )

        x, y, theta = self.get_world_pose()

        x0, y0, theta0 = self.initial_pose

        # Position difference in world coordinates
        dx = x - x0
        dy = y - y0

        # Rotate into the initial robot frame
        local_x = (
            math.cos(theta0) * dx
            + math.sin(theta0) * dy
        )

        local_y = (
            -math.sin(theta0) * dx
            + math.cos(theta0) * dy
        )

        local_theta = self.normalize_angle(
            theta - theta0
        )

        return local_x, local_y, local_theta
