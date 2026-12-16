
import heapq
import math


def dijkstra(graph, start, goal):

    # 1. Initialize distances
    distances = {
        node: math.inf
        for node in graph
    }

    distances[start] = 0

    # 2. Initialize parents
    parents = {
        node: None
        for node in graph
    }

    # 3. Initialize priority queue
    queue = [(0, start)]

    visited = set()

    exploration_order = []

    # 4. Explore the graph
    while queue:

        current_cost, current = heapq.heappop(
            queue
        )

        # Skip already finalized nodes
        if current in visited:
            continue

        visited.add(current)

        exploration_order.append(current)

        # 5. Check whether goal is reached
        if current == goal:
            break

        # 6. Explore neighbouring nodes
        for neighbor, weight in graph[current].items():

            if neighbor in visited:
                continue

            # Calculate new path cost
            new_cost = current_cost + weight

            # 7. Cost relaxation
            if new_cost < distances[neighbor]:

                distances[neighbor] = new_cost

                parents[neighbor] = current

                heapq.heappush(
                    queue,
                    (new_cost, neighbor)
                )

    # 8. Handle unreachable goal
    if distances[goal] == math.inf:

        return [], math.inf, exploration_order

    # 9. Reconstruct shortest path
    path = []

    current = goal

    while current is not None:

        path.append(current)

        current = parents[current]

    path.reverse()

    return path, distances[goal], exploration_order
