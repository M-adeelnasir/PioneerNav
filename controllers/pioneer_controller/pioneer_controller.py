from wall_follower import WallFollower

from controller import Robot

from robot_control import RobotControl
from lidar_sensor import LidarSensor
from obstacle_avoidance import ObstacleAvoidance


robot = Robot()

timestep = int(robot.getBasicTimeStep())

# Initialize motors
control = RobotControl(robot)

# Initialize LiDAR
lidar = LidarSensor(robot, timestep)

# Initialize navigation algorithm
navigator = ObstacleAvoidance(
    safe_distance=0.65,
    clear_distance=0.85,
    turn_clearance=0.45,
    forward_speed=0.2,
    turn_speed=0.5
)

lidar.print_info()

control.stop()

last_log = -1.0


def format_distance(value):

    if value is None:
        return "UNKNOWN"

    return f"{value:.2f} m"


# Main autonomous navigation loop
while robot.step(timestep) != -1:

    # 1. Read environmental information
    distances = navigator.get_sector_distances(
        lidar
    )

    # 2. Make navigation decision
    v, omega, action = navigator.decide(
        distances
    )

    # 3. Execute movement
    control.set_velocity(v, omega)

    # 4. Log robot behaviour every 0.5 seconds
    now = robot.getTime()

    if now - last_log >= 0.5:

        print(
            f"Time: {now:.2f} s | "
            f"Front: {format_distance(distances['front'])} | "
            f"Left: {format_distance(distances['left'])} | "
            f"Right: {format_distance(distances['right'])} | "
            f"Action: {action}"
        )

        last_log = now
