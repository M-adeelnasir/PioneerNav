
import math


class SensorModel:

    def __init__(self, std_dev=0.2):

        if std_dev <= 0:
            raise ValueError(
                "Standard deviation must be positive"
            )

        self.std_dev = std_dev
        self.variance = std_dev ** 2

    def expected_measurement(self, robot_x, wall_x):

        if robot_x > wall_x:
            raise ValueError("Wall must be ahead of robot")

        return wall_x - robot_x

    def likelihood(self, observed, expected):

        residual = observed - expected

        coefficient = 1 / math.sqrt(
            2 * math.pi * self.variance
        )

        exponent = -(
            residual ** 2
        ) / (2 * self.variance)

        return coefficient * math.exp(exponent)
