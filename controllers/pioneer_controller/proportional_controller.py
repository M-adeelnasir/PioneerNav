
class ProportionalController:

    def __init__(
        self,
        kp=1.5,
        min_output=-0.8,
        max_output=0.8
    ):

        self.kp = kp
        self.min_output = min_output
        self.max_output = max_output

    def compute(self, setpoint, measurement):

        # Calculate error
        error = setpoint - measurement

        # Proportional control
        output = self.kp * error

        # Limit the control output
        output = max(
            self.min_output,
            min(self.max_output, output)
        )

        return output
