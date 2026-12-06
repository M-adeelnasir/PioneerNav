
import numpy as np
import math


# Initial state covariance
P = np.diag([
    0.04,  # X variance
    0.09,  # Y variance
    0.01   # Orientation variance
])

# Process noise covariance per step
Q = np.diag([
    0.001,
    0.001,
    0.0001
])

# Robot control inputs
v = 0.3
omega = 0.5
dt = 0.032

theta = 0.0


for step in range(100):

    # Jacobian of the motion model
    F = np.array([
        [1, 0, -v * dt * math.sin(theta)],
        [0, 1,  v * dt * math.cos(theta)],
        [0, 0,  1]
    ])

    # Propagate state uncertainty
    P = F @ P @ F.T + Q

    # Update predicted heading
    theta += omega * dt

    if (step + 1) % 20 == 0:

        print(f"\nStep: {step + 1}")

        print("Covariance matrix:")
        print(P)

        print("Standard deviations:")
        print(np.sqrt(np.diag(P)))
