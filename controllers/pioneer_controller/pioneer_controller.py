
from controller import Robot
from robot_control import RobotControl
from wheel_encoders import WheelEncoders

robot = Robot()

timestep = int(robot.getBasicTimeStep())

control = RobotControl(robot)

encoders = WheelEncoders(
    robot,
    timestep
)

# Wait for the first encoder measurement
if robot.step(timestep) != -1:

    encoders.update()

    total_left = 0.0
    total_right = 0.0

    start_time = robot.getTime()
    last_log = start_time

    stopped = False

    control.move_forward(2.0)

    while robot.step(timestep) != -1:

        now = robot.getTime()
        elapsed = now - start_time

        # Read latest wheel displacements
        distance_left, distance_right = encoders.update()

        # Accumulate signed wheel displacements
        total_left += distance_left
        total_right += distance_right

        left_angle, right_angle = encoders.get_angles()

        # Stop after 3 simulation seconds
        if elapsed >= 3.0 and not stopped:

            control.stop()
            stopped = True

            print("Robot stopped")

        # Print measurements every 0.5 seconds
        if now - last_log >= 0.5:

            print(
                f"Time: {elapsed:.2f} s | "
                f"Left angle: {left_angle:.4f} rad | "
                f"Right angle: {right_angle:.4f} rad | "
                f"Left displacement: {total_left:.4f} m | "
                f"Right displacement: {total_right:.4f} m"
            )

            last_log = now
