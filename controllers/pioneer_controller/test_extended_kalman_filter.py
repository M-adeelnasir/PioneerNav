
import numpy as np
import matplotlib.pyplot as plt

from extended_kalman_filter import (
    ExtendedKalmanFilter,
    motion_model,
    wrap_angle
)


rng = np.random.default_rng(42)

dt = 0.1
steps = 200

velocity_std = 0.08
angular_std = 0.07
sensor_std = 0.15


# Initial estimated pose
x = np.zeros(3)

# Initial state covariance
P = np.diag([0.01, 0.01, 0.04])

# Control noise covariance
M = np.diag([
    velocity_std ** 2,
    angular_std ** 2
])

# Measurement noise covariance
R = np.diag([
    sensor_std ** 2,
    sensor_std ** 2
])


ekf = ExtendedKalmanFilter(
    x=x, P=P, M=M, R=R
)


true_pose = np.zeros(3)
odom_pose = np.zeros(3)

true_trajectory = []
odom_trajectory = []
ekf_trajectory = []

measurements = []
measurement_indices = []

uncertainties = []


for step in range(steps):

    # Actual robot movement
    v = 0.4

    omega = 0.25 if step < 100 else -0.15

    true_pose = motion_model(
        true_pose, v, omega, dt
    )

    # Generate noisy velocity observations
    noisy_v = v + rng.normal(
        0, velocity_std
    )

    noisy_omega = omega + rng.normal(
        0, angular_std
    )

    # Odometry without correction
    odom_pose = motion_model(
        odom_pose,
        noisy_v,
        noisy_omega,
        dt
    )

    # EKF prediction
    ekf.predict(
        noisy_v,
        noisy_omega,
        dt
    )

    # Position sensor updates every 0.5 seconds
    if (step + 1) % 5 == 0:

        measurement = (
            true_pose[:2]
            + rng.normal(0, sensor_std, 2)
        )

        ekf.correct_position(measurement)

        measurements.append(measurement)
        measurement_indices.append(step)

    state, covariance = ekf.get_state()

    true_trajectory.append(true_pose.copy())
    odom_trajectory.append(odom_pose.copy())
    ekf_trajectory.append(state)

    uncertainties.append(
        np.sqrt(np.diag(covariance))
    )


true_trajectory = np.array(true_trajectory)
odom_trajectory = np.array(odom_trajectory)
ekf_trajectory = np.array(ekf_trajectory)

measurements = np.array(measurements)
uncertainties = np.array(uncertainties)


def position_rmse(estimated, actual):

    difference = (
        estimated[:, :2] - actual[:, :2]
    )

    return np.sqrt(
        np.mean(
            np.sum(difference ** 2, axis=1)
        )
    )


def heading_rmse(estimated, actual):

    errors = [
        wrap_angle(a - b)
        for a, b in zip(
            estimated[:, 2],
            actual[:, 2]
        )
    ]

    return np.degrees(
        np.sqrt(np.mean(np.square(errors)))
    )


print("===== EKF EVALUATION =====")

print(
    "Odometry position RMSE:",
    position_rmse(
        odom_trajectory, true_trajectory
    )
)

print(
    "EKF position RMSE:",
    position_rmse(
        ekf_trajectory, true_trajectory
    )
)

print(
    "Odometry heading RMSE:",
    heading_rmse(
        odom_trajectory, true_trajectory
    ),
    "degrees"
)

print(
    "EKF heading RMSE:",
    heading_rmse(
        ekf_trajectory, true_trajectory
    ),
    "degrees"
)


# Graph 1: Compare trajectories
plt.figure(figsize=(9, 8))

plt.plot(
    true_trajectory[:, 0],
    true_trajectory[:, 1],
    label="Ground Truth",
    color="green"
)

plt.plot(
    odom_trajectory[:, 0],
    odom_trajectory[:, 1],
    linestyle="--",
    label="Noisy Odometry"
)

plt.plot(
    ekf_trajectory[:, 0],
    ekf_trajectory[:, 1],
    label="EKF",
    color="red"
)

plt.scatter(
    measurements[:, 0],
    measurements[:, 1],
    alpha=0.4,
    s=12,
    label="Position Measurements"
)

plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("EKF Robot Localization")

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()


# Graph 2: Position error
odom_errors = np.linalg.norm(
    odom_trajectory[:, :2]
    - true_trajectory[:, :2],
    axis=1
)

ekf_errors = np.linalg.norm(
    ekf_trajectory[:, :2]
    - true_trajectory[:, :2],
    axis=1
)

times = np.arange(1, steps + 1) * dt

plt.figure(figsize=(11, 5))

plt.plot(
    times, odom_errors,
    label="Odometry Error"
)

plt.plot(
    times, ekf_errors,
    label="EKF Error"
)

plt.xlabel("Time (s)")
plt.ylabel("Position Error (m)")
plt.title("Localization Error Comparison")

plt.grid(True)
plt.legend()
plt.tight_layout()


# Graph 3: Position uncertainty
plt.figure(figsize=(11, 5))

plt.plot(
    times, uncertainties[:, 0],
    label="X Standard Deviation"
)

plt.plot(
    times, uncertainties[:, 1],
    label="Y Standard Deviation"
)

plt.xlabel("Time (s)")
plt.ylabel("Standard Deviation (m)")
plt.title("EKF Position Uncertainty")

plt.grid(True)
plt.legend()
plt.tight_layout()

plt.show()
