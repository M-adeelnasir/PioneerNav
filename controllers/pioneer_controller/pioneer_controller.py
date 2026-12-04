
from controller import Robot
from robot_control import RobotControl

robot = Robot()

timestep = int(robot.getBasicTimeStep())

control = RobotControl(robot)

# Desired robot velocity
v = 0.3
omega = 0.5

# Calculate wheel velocities
left_speed, right_speed = (
    control.kinematics.inverse_kinematics(
        v, omega
    )
)

print("Desired linear velocity:", v)
print("Desired angular velocity:", omega)

print(f"Left wheel: {left_speed:.4f} rad/s")
print(f"Right wheel: {right_speed:.4f} rad/s")

# Verify using forward kinematics
predicted_v, predicted_omega = (
    control.kinematics.forward_kinematics(
        left_speed,
        right_speed
    )
)

print("Predicted linear velocity:", predicted_v)
print("Predicted angular velocity:", predicted_omega)

start_time = robot.getTime()

stopped = False

control.set_velocity(v, omega)

while robot.step(timestep) != -1:

    elapsed = robot.getTime() - start_time

    if elapsed >= 3.0 and not stopped:

        control.stop()

        stopped = True

        print("Robot stopped")
