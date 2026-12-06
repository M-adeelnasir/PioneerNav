
import math

from velocity_motion_model import VelocityMotionModel


model = VelocityMotionModel()

initial_pose = (0.0, 0.0, 0.0)


experiments = [
    ("Straight movement", 0.5, 0.0, 2.0),
    ("Rotation in place", 0.0, 0.5, 2.0),
    ("Left circular movement", 0.3, 0.5, 2.0),
    ("Right circular movement", 0.3, -0.5, 2.0)
]


for name, v, omega, dt in experiments:

    x, y, theta = model.predict(
        previous_pose=initial_pose,
        linear_velocity=v,
        angular_velocity=omega,
        dt=dt
    )

    print(f"\n{name}")

    print(f"X: {x:.4f} m")
    print(f"Y: {y:.4f} m")
    print(f"Theta: {math.degrees(theta):.2f} degrees")
