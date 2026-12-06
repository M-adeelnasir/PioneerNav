
import numpy as np
import matplotlib.pyplot as plt

from kalman_filter_nd import KalmanFilterND


rng = np.random.default_rng(42)

dt = 0.1
steps = 100

true_velocity = 1.0

sensor_std = 0.15
acceleration_std = 0.2


# Initial state
x = np.array([
    [0.0],
    [0.0]
])

# Initial uncertainty
P = np.diag([1.0, 1.0])


# State transition matrix
A = np.array([
    [1.0, dt],
    [0.0, 1.0]
])

# Control matrix
B = np.array([
    [0.5 * dt ** 2],
    [dt]
])

# Sensor measures only position
H = np.array([
    [1.0, 0.0]
])

# Process noise covariance
Q = acceleration_std ** 2 * (B @ B.T)

# Measurement noise covariance
R = np.array([
    [sensor_std ** 2]
])


kf = KalmanFilterND(
    x=x,
    P=P,
    A=A,
    B=B,
    H=H,
    Q=Q,
    R=R
)


times = np.arange(1, steps + 1) * dt

true_positions = true_velocity * times

measurements = true_positions + rng.normal(
    0, sensor_std, steps
)

estimated_positions = []
estimated_velocities = []

position_variances = []
velocity_variances = []


for measurement in measurements:

    # Prediction: assume zero commanded acceleration
    kf.predict(u=[0.0])

    # Correction: position measurement only
    state, covariance = kf.correct([measurement])

    estimated_positions.append(state[0, 0])
    estimated_velocities.append(state[1, 0])

    position_variances.append(covariance[0, 0])
    velocity_variances.append(covariance[1, 1])


estimated_positions = np.array(estimated_positions)
estimated_velocities = np.array(estimated_velocities)


# Evaluation
def rmse(estimates, actual):
    return np.sqrt(
        np.mean((estimates - actual) ** 2)
    )


print("===== LOCALIZATION RESULTS =====")

print(
    f"Sensor position RMSE: "
    f"{rmse(measurements, true_positions):.4f} m"
)

print(
    f"Kalman position RMSE: "
    f"{rmse(estimated_positions, true_positions):.4f} m"
)

print(
    f"Velocity RMSE: "
    f"{rmse(estimated_velocities, true_velocity):.4f} m/s"
)

print(
    f"Final estimated position: "
    f"{estimated_positions[-1]:.4f} m"
)

print(
    f"Final estimated velocity: "
    f"{estimated_velocities[-1]:.4f} m/s"
)


# Graph 1: Position estimation
plt.figure(figsize=(11, 5))

plt.plot(
    times, true_positions,
    label="Ground Truth"
)

plt.scatter(
    times, measurements,
    s=10, alpha=0.5,
    label="Noisy Measurements"
)

plt.plot(
    times, estimated_positions,
    label="Kalman Estimate"
)

plt.xlabel("Time (s)")
plt.ylabel("Position (m)")
plt.title("Position Estimation")

plt.legend()
plt.grid(True)
plt.tight_layout()


# Graph 2: Velocity estimation
plt.figure(figsize=(11, 5))

plt.axhline(
    true_velocity,
    linestyle="--",
    label="Actual Velocity"
)

plt.plot(
    times, estimated_velocities,
    label="Estimated Velocity"
)

plt.xlabel("Time (s)")
plt.ylabel("Velocity (m/s)")
plt.title("Velocity Estimation Without a Velocity Sensor")

plt.legend()
plt.grid(True)
plt.tight_layout()


# Graph 3: Position uncertainty
plt.figure(figsize=(11, 5))

plt.plot(times, position_variances)

plt.xlabel("Time (s)")
plt.ylabel("Position Variance (m²)")
plt.title("Position Estimation Uncertainty")

plt.grid(True)
plt.tight_layout()


# Graph 4: Velocity uncertainty
plt.figure(figsize=(11, 5))

plt.plot(times, velocity_variances)

plt.xlabel("Time (s)")
plt.ylabel("Velocity Variance (m²/s²)")
plt.title("Velocity Estimation Uncertainty")

plt.grid(True)
plt.tight_layout()

plt.show()
