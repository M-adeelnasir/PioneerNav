
import numpy as np


class KalmanFilterND:

    def __init__(self, x, P, A, B, H, Q, R):

        # State vector
        self.x = np.array(x, dtype=float).reshape(-1, 1)

        # Covariance matrices
        self.P = np.array(P, dtype=float)
        self.Q = np.array(Q, dtype=float)
        self.R = np.array(R, dtype=float)

        # System model
        self.A = np.array(A, dtype=float)
        self.B = np.array(B, dtype=float)
        self.H = np.array(H, dtype=float)

        # Identity matrix
        self.I = np.eye(len(self.x))

        self.K = np.zeros(
            (len(self.x), self.H.shape[0])
        )

    def predict(self, u=None):

        if u is None:
            u = np.zeros((self.B.shape[1], 1))
        else:
            u = np.array(u, dtype=float).reshape(-1, 1)

        # Predict state
        self.x = self.A @ self.x + self.B @ u

        # Predict covariance
        self.P = (
            self.A @ self.P @ self.A.T + self.Q
        )

        return self.x.copy(), self.P.copy()

    def correct(self, z):

        z = np.array(z, dtype=float).reshape(-1, 1)

        # Innovation
        innovation = z - self.H @ self.x

        # Innovation covariance
        S = (
            self.H @ self.P @ self.H.T + self.R
        )

        # Kalman gain
        self.K = np.linalg.solve(
            S,
            (self.P @ self.H.T).T
        ).T

        # Correct state
        self.x = self.x + self.K @ innovation

        # Correct covariance (Joseph form)
        J = self.I - self.K @ self.H

        self.P = (
            J @ self.P @ J.T
            + self.K @ self.R @ self.K.T
        )

        return self.x.copy(), self.P.copy()

    def get_state(self):

        return self.x.copy(), self.P.copy()
