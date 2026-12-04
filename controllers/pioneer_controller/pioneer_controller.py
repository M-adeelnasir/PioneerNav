
from controller import Robot
from robot_control import RobotControl

robot = Robot()

timestep = int(robot.getBasicTimeStep())

control = RobotControl(robot)

print("Maximum motor speed:", control.max_speed)

start_time = robot.getTime()

previous_state = None

while robot.step(timestep) != -1:

    elapsed = robot.getTime() - start_time

    if elapsed < 3.0:

        state = "FORWARD"
        control.move_forward(2.0)

    elif elapsed < 5.0:

        state = "ROTATE_LEFT"
        control.rotate_left(2.0)

    elif elapsed < 8.0:

        state = "FORWARD"
        control.move_forward(2.0)

    elif elapsed < 10.0:

        state = "ROTATE_RIGHT"
        control.rotate_right(2.0)

    elif elapsed < 13.0:

        state = "BACKWARD"
        control.move_backward(2.0)

    else:

        state = "STOPPED"
        control.stop()

    # Log only when the robot changes state
    if state != previous_state:

        print(f"Time: {elapsed:.2f} | State: {state}")

        previous_state = state
