
import math
import numpy as np


def wrap_angle(angle):
    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def motion_model(state, v, omega, dt):

    x, y, theta = state

    return np.array([
        x + v * dt * math.cos(theta),
        y + v * dt * math.sin(theta),
        wrap_angle(theta + omega * dt)
    ])


def motion_jacobians(state, v, dt):

    theta = state[2]

    cos_theta = math.cos(theta)
    sin_theta = math.sin(theta)

    # Jacobian with respect to state
    F = np.array([
        [1, 0, -v * dt * sin_theta],
        [0, 1,  v * dt * cos_theta],
        [0, 0, 1]
    ])

    # Jacobian with respect to controls
    G = np.array([
        [dt * cos_theta, 0],
        [dt * sin_theta, 0],
        [0, dt]
    ])

    return F, G


class ExtendedKalmanFilter:

    def __init__(self, x, P, M, R):

        self.x = np.array(
            x, dtype=float
        ).reshape(3)

        self.P = np.array(P, dtype=float)
        self.M = np.array(M, dtype=float)
        self.R = np.array(R, dtype=float)

        # Sensor measures x and y
        self.H = np.array([
            [1, 0, 0],
            [0, 1, 0]
        ], dtype=float)

        self.K = np.zeros((3, 2))

    def predict(self, v, omega, dt):

        # Calculate Jacobians using previous state
        F, G = motion_jacobians(
            self.x, v, dt
        )

        # Transform control uncertainty
        Q = G @ self.M @ G.T

        # Predict state
        self.x = motion_model(
            self.x, v, omega, dt
        )

        # Predict covariance
        self.P = (
            F @ self.P @ F.T + Q
        )

        return self.x.copy(), self.P.copy()

    def correct_position(self, z):

        z = np.asarray(z, dtype=float).reshape(2)

        H = self.H
        R = self.R

        # Expected measurement
        expected = H @ self.x

        # Innovation
        innovation = z - expected

        # Innovation covariance
        S = H @ self.P @ H.T + R

        # Kalman gain
        self.K = np.linalg.solve(
            S,
            (self.P @ H.T).T
        ).T

        # Correct state
        self.x += self.K @ innovation

        self.x[2] = wrap_angle(self.x[2])

        # Joseph form covariance correction
        I = np.eye(3)
        J = I - self.K @ H

        self.P = (
            J @ self.P @ J.T
            + self.K @ R @ self.K.T
        )

        # Preserve covariance symmetry
        self.P = (self.P + self.P.T) / 2

        return self.x.copy(), self.P.copy()

    def get_state(self):

        return self.x.copy(), self.P.copy()
