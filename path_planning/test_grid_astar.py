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

planner = GridAStar(grid)

path, cost, explored = planner.plan(start, goal)

print("Optimal path:", path)
print("Total cost:", cost)
print("Explored nodes:", len(explored))

assert cost == 10
assert path[0] == start
assert path[-1] == goal

print("All tests passed!")