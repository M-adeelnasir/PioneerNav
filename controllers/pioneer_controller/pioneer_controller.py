
import math

from controller import Robot

from robot_control import RobotControl
from wheel_encoders import WheelEncoders
from odometry import Odometry
from goal_navigator import GoalNavigator


# ==========================================
# 1. Initialize robot
# ==========================================

robot = Robot()

timestep = int(robot.getBasicTimeStep())


# ==========================================
# 2. Robot physical parameters
# ==========================================

WHEEL_RADIUS = 0.0975
WHEEL_SEPARATION = 0.33


# ==========================================
# 3. Initialize motor controller
# ==========================================

control = RobotControl(robot)


# ==========================================
# 4. Initialize wheel encoders
# ==========================================

encoders = WheelEncoders(
    robot,
    timestep,
    wheel_radius=WHEEL_RADIUS
)


# ==========================================
# 5. Initialize odometry
# ==========================================

odometry = Odometry(
    wheel_separation=WHEEL_SEPARATION,
    initial_x=0.0,
    initial_y=0.0,
    initial_theta=0.0
)


# ==========================================
# 6. Initialize goal navigator
# ==========================================

navigator = GoalNavigator(
    goal_x=2.0,
    goal_y=1.5,

    kv=0.5,
    k_theta=1.5,

    max_linear_speed=0.3,
    max_angular_speed=0.8,

    goal_tolerance=0.1,
    heading_tolerance=15.0
)


# ==========================================
# 7. Initial configuration
# ==========================================

control.stop()

last_log = -1.0
goal_reached = False

print("\n===== GOAL-BASED NAVIGATION =====")

print(
    f"Goal: ({navigator.goal_x}, "
    f"{navigator.goal_y})"
)

print("Starting pose: (0, 0, 0)")
print("=================================\n")


# ==========================================
# 8. Main navigation loop
# ==========================================

while robot.step(timestep) != -1:

    # --------------------------------------
    # Step 1: Read wheel displacements
    # --------------------------------------

    distance_left, distance_right = (
        encoders.update()
    )

    # --------------------------------------
    # Step 2: Update odometry
    # --------------------------------------

    odometry.update(
        distance_left,
        distance_right
    )

    # --------------------------------------
    # Step 3: Get current estimated pose
    # --------------------------------------

    x, y, theta = odometry.get_pose()

    # --------------------------------------
    # Step 4: Calculate navigation errors
    # --------------------------------------

    distance, heading_error = (
        navigator.calculate_errors(
            x, y, theta
        )
    )

    # --------------------------------------
    # Step 5: Generate velocity commands
    # --------------------------------------

    if not goal_reached:

        v, omega, action = navigator.decide(
            x, y, theta
        )

        if action == "GOAL_REACHED":
            goal_reached = True

            print("\n===== GOAL REACHED =====")

            print(
                f"Final estimated position: "
                f"({x:.3f}, {y:.3f})"
            )

            print(
                f"Remaining distance: "
                f"{distance:.3f} m"
            )

            print("========================\n")

    else:

        v = 0.0
        omega = 0.0
        action = "GOAL_REACHED"

    # --------------------------------------
    # Step 6: Execute movement
    # --------------------------------------

    control.set_velocity(v, omega)

    # --------------------------------------
    # Step 7: Periodic logging
    # --------------------------------------

    now = robot.getTime()

    if now - last_log >= 0.5:

        print(
            f"Time: {now:.2f} s | "
            f"Action: {action}"
        )

        print(
            f"Pose: "
            f"x={x:.3f} m, "
            f"y={y:.3f} m, "
            f"theta={math.degrees(theta):.2f} deg"
        )

        print(
            f"Distance: {distance:.3f} m | "
            f"Heading error: "
            f"{math.degrees(heading_error):.2f} deg"
        )

        print(
            f"v: {v:.3f} m/s | "
            f"omega: {omega:.3f} rad/s"
        )

        print("-" * 70)

        last_log = now
