
import math

from goal_navigator import GoalNavigator


navigator = GoalNavigator(
    goal_x=5.0,
    goal_y=4.0
)

test_cases = [
    (1.0, 1.0, 0.0),
    (1.0, 1.0, 30.0),
    (1.0, 1.0, 90.0),
    (4.8, 4.0, 0.0),
    (4.95, 4.0, 0.0),
    (5.0, 4.0, 0.0)
]

for x, y, theta_deg in test_cases:

    theta = math.radians(theta_deg)

    distance, heading_error = (
        navigator.calculate_errors(x, y, theta)
    )

    v, omega, action = navigator.decide(
        x, y, theta
    )

    print(
        f"Pose: ({x}, {y}, {theta_deg} degrees)"
    )

    print(f"Distance: {distance:.3f} m")

    print(
        f"Heading error: "
        f"{math.degrees(heading_error):.2f} degrees"
    )

    print(
        f"v: {v:.3f} | "
        f"omega: {omega:.3f} | "
        f"Action: {action}"
    )

    print("-" * 60)


# Verify navigation decisions

assert navigator.decide(
    1.0, 1.0, 0.0
)[2] == "ROTATE_TO_GOAL"

assert navigator.decide(
    1.0, 1.0, math.radians(30)
)[2] == "MOVE_TO_GOAL"

assert navigator.decide(
    4.95, 4.0, 0.0
) == (0.0, 0.0, "GOAL_REACHED")

assert math.isclose(
    navigator.normalize_angle(math.radians(-340)),
    math.radians(20),
    abs_tol=1e-9
)

print("All assertions passed.")
