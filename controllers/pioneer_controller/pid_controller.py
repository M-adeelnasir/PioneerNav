
class PIDController:

    def __init__(
        self,
        kp=1.5,
        ki=0.1,
        kd=0.5,
        integral_limit=1.0,
        output_limit=0.8,
        alpha=0.8
    ):

        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral_limit = integral_limit
        self.output_limit = output_limit

        # Derivative smoothing factor
        self.alpha = alpha

        self.reset()

    def compute(self, setpoint, measurement, dt):

        if dt <= 0:
            raise ValueError("dt must be positive")

        # 1. Calculate current error
        error = setpoint - measurement

        # 2. Proportional component
        p = self.kp * error

        # 3. Derivative component
        if self.previous_error is None:
            raw_derivative = 0.0
        else:
            raw_derivative = (
                error - self.previous_error
            ) / dt

# With alpha = 0.8, we use 80% of the previous filtered derivative and 20% of the current raw derivative.
        # Filter derivative noise
        self.derivative = (
            self.alpha * self.derivative
            + (1 - self.alpha) * raw_derivative
        )

        d = self.kd * self.derivative

        # 4. Calculate candidate integral
        candidate_integral = (
            self.integral + error * dt
        )

        # Integral clamping
        candidate_integral = max(
            -self.integral_limit,
            min(
                self.integral_limit,
                candidate_integral
            )
        )

        # Check whether integration would
        # worsen output saturation
        candidate_output = (
            p + self.ki * candidate_integral + d
        )

        windup = (
            (candidate_output > self.output_limit
             and error > 0)
            or
            (candidate_output < -self.output_limit
             and error < 0)
        )

        # Conditional integration
        if self.ki == 0:
            self.integral = 0.0
        elif not windup:
            self.integral = candidate_integral

        i = self.ki * self.integral

        # 5. Combine all components
        output = p + i + d

        # 6. Save current error
        self.previous_error = error

        # Store components for debugging
        self.p_term = p
        self.i_term = i
        self.d_term = d

        # 7. Output saturation
        return max(
            -self.output_limit,
            min(self.output_limit, output)
        )

    def reset(self):

        self.integral = 0.0
        self.previous_error = None
        self.derivative = 0.0

        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0
