
import heapq
import math


class GridDijkstra:

    def __init__(self, grid):

        if not grid or not grid[0]:
            raise ValueError("Grid cannot be empty")

        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0])

        if any(len(row) != self.cols for row in grid):
            raise ValueError("Grid must be rectangular")

        self.directions = [
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1)
        ]

    def is_valid(self, position):

        row, col = position

        return (
            0 <= row < self.rows
            and 0 <= col < self.cols
            and self.grid[row][col] == 0
        )

    def get_neighbors(self, position):

        row, col = position
        neighbors = []

        for dr, dc in self.directions:

            neighbor = (row + dr, col + dc)

            if self.is_valid(neighbor):
                neighbors.append((neighbor, 1.0))

        return neighbors

    def reconstruct_path(self, parents, goal):

        path = []
        current = goal

        while current is not None:

            path.append(current)
            current = parents[current]

        return path[::-1]

    def plan(self, start, goal):

        if not self.is_valid(start):
            raise ValueError("Invalid start position")

        if not self.is_valid(goal):
            raise ValueError("Invalid goal position")

        distances = {start: 0.0}
        parents = {start: None}

        queue = [(0.0, start)]

        visited = set()
        explored = []

        while queue:

            current_cost, current = heapq.heappop(queue)

            if current in visited:
                continue

            visited.add(current)
            explored.append(current)

            if current == goal:

                path = self.reconstruct_path(
                    parents, goal
                )

                return path, current_cost, explored

            for neighbor, weight in self.get_neighbors(current):

                if neighbor in visited:
                    continue

                new_cost = current_cost + weight

                old_cost = distances.get(
                    neighbor, math.inf
                )

                if new_cost < old_cost:

                    distances[neighbor] = new_cost
                    parents[neighbor] = current

                    heapq.heappush(
                        queue,
                        (new_cost, neighbor)
                    )

        return [], math.inf, explored
