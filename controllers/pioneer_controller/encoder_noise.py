
import random


class EncoderNoise:

    def __init__(
        self,
        wheel_radius=0.0975,
        mean=0.0,
        std_dev=0.0001,
        seed=42
    ):

        if std_dev < 0:
            raise ValueError(
                "Standard deviation cannot be negative"
            )

        self.wheel_radius = wheel_radius

        self.mean = mean
        self.std_dev = std_dev

        # Reproducible random generator
        self.rng = random.Random(seed)

    def apply(self, distance_left, distance_right):

        # Generate independent angular noise
        noise_left = self.rng.gauss(
            self.mean,
            self.std_dev
        )

        noise_right = self.rng.gauss(
            self.mean,
            self.std_dev
        )

        # Convert angular noise into linear noise
        linear_noise_left = (
            self.wheel_radius * noise_left
        )

        linear_noise_right = (
            self.wheel_radius * noise_right
        )

        # Corrupt measured wheel displacements
        noisy_left = (
            distance_left + linear_noise_left
        )

        noisy_right = (
            distance_right + linear_noise_right
        )

        return noisy_left, noisy_right
