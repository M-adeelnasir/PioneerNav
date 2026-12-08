
import math


class ObstacleAvoidance:

    def __init__(
        self,
        safe_distance=0.65,
        clear_distance=0.85,
        turn_clearance=0.45,
        forward_speed=0.2,
        turn_speed=0.5
    ):

        self.safe_distance = safe_distance
        self.clear_distance = clear_distance
        self.turn_clearance = turn_clearance

        self.forward_speed = forward_speed
        self.turn_speed = turn_speed

        self.turn_direction = 0

    def get_sector_distances(self, lidar):

        ranges = lidar.get_ranges()

        sectors = {
            "left": [],
            "front": [],
            "right": []
        }

        for i, distance in enumerate(ranges):

            # Convert scan index to beam angle
            angle = (
                lidar.fov / 2
                - (i + 0.5) * lidar.fov / len(ranges)
            )

            angle = math.degrees(angle)

            if -25 <= angle <= 25:
                sector = "front"

            elif 25 < angle <= 90:
                sector = "left"

            elif -90 <= angle < -25:
                sector = "right"

            else:
                continue

            if lidar.is_valid(distance):
                sectors[sector].append(distance)
            else:
                sectors[sector].append(None)

        distances = {}

        for name, values in sectors.items():

            if not values or None in values:
                distances[name] = None

            else:
                distances[name] = min(values)

        return distances

    def decide(self, distances):

        front = distances["front"]
        left = distances["left"]
        right = distances["right"]

        # Stop if front measurements are unknown
        if front is None:
            return 0.0, 0.0, "STOP_UNKNOWN"

        # Continue an existing turn until clear
        if self.turn_direction != 0:

            if front >= self.clear_distance:
                self.turn_direction = 0

            else:

                side = (
                    left if self.turn_direction == 1
                    else right
                )

                if side is None or side < self.turn_clearance:
                    return 0.0, 0.0, "STOP_BLOCKED"

                return self.turn_command()

        # Path ahead is clear
        if front >= self.safe_distance:

            return (
                self.forward_speed,
                0.0,
                "FORWARD"
            )

        # Obstacle ahead: choose a turning direction
        left_clear = (
            left is not None
            and left >= self.turn_clearance
        )

        right_clear = (
            right is not None
            and right >= self.turn_clearance
        )

        if left_clear and right_clear:

            self.turn_direction = (
                1 if left >= right else -1
            )

        elif left_clear:
            self.turn_direction = 1

        elif right_clear:
            self.turn_direction = -1

        else:
            return 0.0, 0.0, "STOP_BLOCKED"

        return self.turn_command()

    def turn_command(self):

        action = (
            "TURN_LEFT"
            if self.turn_direction == 1
            else "TURN_RIGHT"
        )

        return (
            0.0,
            self.turn_direction * self.turn_speed,
            action
        )
