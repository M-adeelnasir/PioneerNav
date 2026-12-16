
import matplotlib.pyplot as plt
import numpy as np

from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

from grid_dijkstra import GridDijkstra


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

planner = GridDijkstra(grid)

path, cost, explored = planner.plan(start, goal)

print("===== GRID DIJKSTRA =====")
print("Start:", start)
print("Goal:", goal)
print("Path:", path)
print("Total cost:", cost)
print("Explored cells:", len(explored))

assert path[0] == start
assert path[-1] == goal
assert cost == 10.0
assert all(planner.is_valid(cell) for cell in path)

for a, b in zip(path, path[1:]):
    assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1

blocked = GridDijkstra([
    [0, 1, 0],
    [0, 1, 0],
    [0, 1, 0]
])

assert blocked.plan((0, 0), (0, 2))[0] == []
assert planner.plan(start, start)[1] == 0

print("All assertions passed.")

# Prepare visualization
display_grid = np.array(grid)

for row, col in explored:
    display_grid[row, col] = 2

for row, col in path:
    display_grid[row, col] = 3

display_grid[start] = 4
display_grid[goal] = 5

colors = [
    "white",
    "black",
    "lightblue",
    "lightgreen",
    "blue",
    "green"
]

cmap = ListedColormap(colors)

fig, ax = plt.subplots(figsize=(8, 7))

ax.imshow(
    display_grid,
    cmap=cmap,
    vmin=0,
    vmax=5
)

if path:

    path_rows = [p[0] for p in path]
    path_cols = [p[1] for p in path]

    ax.plot(
        path_cols,
        path_rows,
        color="darkgreen",
        marker="o",
        linewidth=2
    )

ax.set_xticks(range(len(grid[0])))
ax.set_yticks(range(len(grid)))

ax.set_xticks(
    np.arange(-0.5, len(grid[0]), 1),
    minor=True
)

ax.set_yticks(
    np.arange(-0.5, len(grid), 1),
    minor=True
)

ax.grid(which="minor", color="gray")

ax.set_xlabel("Column")
ax.set_ylabel("Row")

ax.set_title(
    f"Dijkstra | Cost: {cost} | "
    f"Explored: {len(explored)}"
)

labels = [
    "Free",
    "Obstacle",
    "Explored",
    "Path",
    "Start",
    "Goal"
]

legend = [
    Patch(facecolor=color, edgecolor="gray", label=label)
    for color, label in zip(colors, labels)
]

ax.legend(
    handles=legend,
    loc="upper left",
    bbox_to_anchor=(1.02, 1)
)

plt.tight_layout()
plt.show()
