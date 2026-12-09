
import math

from pid_controller import PIDController


pid = PIDController(
    kp=1.5,
    ki=0.4,
    kd=0.5,
    alpha=0.0
)

setpoint = 0.8
dt = 0.5

measurements = [
    1.2,
    1.0,
    0.9,
    0.8,
    0.75
]

print("===== PID CONTROLLER TEST =====")

for step, measurement in enumerate(measurements):

    output = pid.compute(
        setpoint,
        measurement,
        dt
    )

    print(
        f"Step: {step + 1} | "
        f"Distance: {measurement:.2f} | "
        f"Error: {setpoint - measurement:.2f} | "
        f"P: {pid.p_term:.3f} | "
        f"I: {pid.i_term:.3f} | "
        f"D: {pid.d_term:.3f} | "
        f"Output: {output:.3f}"
    )


# Test proportional control
pid = PIDController(kp=1.5, ki=0, kd=0)

assert math.isclose(
    pid.compute(0.8, 1.0, 0.5),
    -0.3,
    abs_tol=1e-9
)


# Test output saturation
pid = PIDController(kp=10, ki=0, kd=0)

assert math.isclose(
    pid.compute(0.8, 1.5, 0.5),
    -0.8,
    abs_tol=1e-9
)


# Test integral anti-windup
pid = PIDController(kp=10, ki=1, kd=0)

pid.compute(0.8, 0.3, 0.5)

assert pid.integral == 0.0


# Test reset
pid.reset()

assert pid.integral == 0.0
assert pid.previous_error is None

print("All assertions passed.")
