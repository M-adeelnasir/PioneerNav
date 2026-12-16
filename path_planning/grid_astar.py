import heapq
import math

from grid_dijkstra import GridDijkstra


class GridAStar(GridDijkstra):

    def heuristic(self, current, goal):
        return (
            abs(current[0] - goal[0])
            + abs(current[1] - goal[1])
        )

    def plan(self, start, goal):

        if not self.is_valid(start):
            raise ValueError("Invalid start position")

        if not self.is_valid(goal):
            raise ValueError("Invalid goal position")

        g_costs = {start: 0.0}
        parents = {start: None}

        h = self.heuristic(start, goal)

        queue = [(h, h, 0.0, start)]

        visited = set()
        explored = []

        while queue:

            f, h, g, current = heapq.heappop(queue)

            if current in visited:
                continue

            visited.add(current)
            explored.append(current)

            if current == goal:
                return (
                    self.reconstruct_path(parents, goal),
                    g,
                    explored
                )

            for neighbor, weight in self.get_neighbors(current):

                if neighbor in visited:
                    continue

                new_g = g + weight

                if new_g < g_costs.get(neighbor, math.inf):

                    g_costs[neighbor] = new_g
                    parents[neighbor] = current

                    new_h = self.heuristic(neighbor, goal)
                    new_f = new_g + new_h

                    heapq.heappush(
                        queue,
                        (new_f, new_h, new_g, neighbor)
                    )

        return [], math.inf, explored