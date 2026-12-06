
class KalmanFilter:

    def __init__(
        self,
        initial_position=0.0,
        initial_variance=0.0,
        process_variance=0.01,
        measurement_variance=0.04
    ):

        if initial_variance < 0:
            raise ValueError("Invalid initial variance")

        if process_variance < 0:
            raise ValueError("Invalid process variance")

        if measurement_variance <= 0:
            raise ValueError("Invalid measurement variance")

        self.x = initial_position

        self.P = initial_variance
        self.Q = process_variance
        self.R = measurement_variance

        self.K = 0.0

    def predict(self, movement):

        # Predict position
        self.x = self.x + movement

        # Predict uncertainty
        self.P = self.P + self.Q

        return self.x, self.P

    def correct(self, measurement):

        # Calculate Kalman gain
        self.K = self.P / (self.P + self.R)

        # Calculate measurement innovation
        innovation = measurement - self.x

        # Correct position estimate
        self.x = self.x + self.K * innovation

        # Correct uncertainty
        self.P = (1 - self.K) * self.P

        return self.x, self.P

    def get_state(self):

        return self.x, self.P
