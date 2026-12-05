
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt


project_root = Path(__file__).resolve().parent

file_path = project_root / "data" / "trajectory.csv"

times = []
x_positions = []
y_positions = []
orientations = []

# Read recorded odometry data
with file_path.open("r", encoding="utf-8") as file:

    reader = csv.DictReader(file)

    for row in reader:

        times.append(float(row["time"]))
        x_positions.append(float(row["x"]))
        y_positions.append(float(row["y"]))
        orientations.append(float(row["theta"]))

# Create trajectory plot
plt.figure(figsize=(9, 8))

plt.plot(
    x_positions,
    y_positions,
    label="Odometry trajectory",
    linewidth=2
)

# Mark starting position
plt.scatter(
    x_positions[0],
    y_positions[0],
    color="green",
    s=80,
    label="Start"
)

# Mark ending position
plt.scatter(
    x_positions[-1],
    y_positions[-1],
    color="red",
    s=80,
    label="End"
)

# Visualize robot orientation at intervals
for i in range(0, len(x_positions), 25):

    theta = orientations[i]

    plt.arrow(
        x_positions[i],
        y_positions[i],
        0.05 * math.cos(theta),
        0.05 * math.sin(theta),
        head_width=0.02,
        color="orange",
        length_includes_head=True
    )

plt.xlabel("X position (meters)")
plt.ylabel("Y position (meters)")
plt.title("PioneerNav - Estimated Robot Trajectory")

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()

# Save the visualization
plt.savefig(
    project_root / "data" / "trajectory.png",
    dpi=150
)

plt.show()
