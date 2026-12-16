from grid_dijkstra import GridDijkstra
from grid_astar import GridAStar


grid = [
    [0, 0, 0, 0, 0, 0],
    [0, 0, 1, 0, 0, 0],
    [0, 0, 1, 0, 0, 0],
    [0, 0, 1, 0, 0, 0],
    [0, 0, 1, 0, 0, 0],
    [0, 0, 0, 0, 0, 0]
]

start = (1, 0)
goal = (4, 5)

planners = {
    "Dijkstra": GridDijkstra(grid),
    "A*": GridAStar(grid)
}

for name, planner in planners.items():

    path, cost, explored = planner.plan(start, goal)

    print(f"\n{name}")
    print(f"Path cost: {cost}")
    print(f"Path length: {len(path)}")
    print(f"Explored nodes: {len(explored)}")