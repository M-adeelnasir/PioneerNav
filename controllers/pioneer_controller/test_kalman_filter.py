
import math
import random

import matplotlib.pyplot as plt

from kalman_filter import KalmanFilter


rng = random.Random(42)

steps = 100

movement = 0.2

motion_std = 0.04
sensor_std = 0.15


kf = KalmanFilter(
    initial_position=0.0,
    initial_variance=0.0,
    process_variance=motion_std ** 2,
    measurement_variance=sensor_std ** 2
)


true_position = 0.0
odometry_position = 0.0

true_positions = []
odometry_positions = []
sensor_positions = []
kalman_positions = []

variances = []
kalman_gains = []


for step in range(steps):

    # 1. Actual robot movement
    true_position += movement

    # 2. Simulate noisy encoder displacement
    noisy_movement = movement + rng.gauss(
        0, motion_std
    )

    odometry_position += noisy_movement

    # 3. Simulate a noisy position measurement
    measurement = true_position + rng.gauss(
        0, sensor_std
    )

    # 4. Kalman prediction using odometry
    kf.predict(noisy_movement)

    # 5. Kalman correction using the sensor
    estimated_position, variance = kf.correct(
        measurement
    )

    # 6. Record results
    true_positions.append(true_position)
    odometry_positions.append(odometry_position)
    sensor_positions.append(measurement)
    kalman_positions.append(estimated_position)

    variances.append(variance)
    kalman_gains.append(kf.K)


def rmse(estimates, ground_truth):

    errors = [
        (estimated - actual) ** 2
        for estimated, actual
        in zip(estimates, ground_truth)
    ]

    return math.sqrt(
        sum(errors) / len(errors)
    )


print("===== LOCALIZATION EVALUATION =====")

print(
    f"Odometry RMSE: "
    f"{rmse(odometry_positions, true_positions):.4f} m"
)

print(
    f"Sensor RMSE: "
    f"{rmse(sensor_positions, true_positions):.4f} m"
)

print(
    f"Kalman Filter RMSE: "
    f"{rmse(kalman_positions, true_positions):.4f} m"
)


# Plot 1: Compare localization estimates
plt.figure(figsize=(12, 6))

plt.plot(
    true_positions,
    label="Ground Truth",
    color="green",
    linewidth=2
)

plt.plot(
    odometry_positions,
    label="Noisy Odometry",
    linestyle="--"
)

plt.scatter(
    range(steps),
    sensor_positions,
    label="Sensor Measurements",
    s=10,
    alpha=0.4
)

plt.plot(
    kalman_positions,
    label="Kalman Filter",
    color="red"
)

plt.xlabel("Time Step (zero-based)")
plt.ylabel("Position (m)")
plt.title("Kalman Filter Localization")

plt.grid(True)
plt.legend()
plt.tight_layout()


# Plot 2: Compare localization errors
plt.figure(figsize=(12, 5))

plt.plot(
    [
        abs(x - true)
        for x, true in zip(
            odometry_positions,
            true_positions
        )
    ],
    label="Odometry Error"
)

plt.plot(
    [
        abs(x - true)
        for x, true in zip(
            kalman_positions,
            true_positions
        )
    ],
    label="Kalman Filter Error"
)

plt.xlabel("Time Step (zero-based)")
plt.ylabel("Absolute Position Error (m)")
plt.title("Localization Error Comparison")

plt.grid(True)
plt.legend()
plt.tight_layout()


# Plot 3: Kalman uncertainty
plt.figure(figsize=(10, 5))

plt.plot(variances)

plt.xlabel("Time Step (zero-based)")
plt.ylabel("Position Variance (m²)")
plt.title("Kalman Filter Uncertainty")

plt.grid(True)
plt.tight_layout()

plt.show()
