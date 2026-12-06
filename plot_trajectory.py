
import csv
from pathlib import Path

import matplotlib.pyplot as plt


project_root = Path(__file__).resolve().parent

file_path = project_root / "data" / "trajectory.csv"

estimated_x = []
estimated_y = []

true_x = []
true_y = []

with file_path.open("r", encoding="utf-8") as file:

    reader = csv.DictReader(file)

    for row in reader:

        estimated_x.append(float(row["x"]))
        estimated_y.append(float(row["y"]))

        true_x.append(float(row["true_x"]))
        true_y.append(float(row["true_y"]))


plt.figure(figsize=(10, 8))

# Ground truth trajectory
plt.plot(
    true_x,
    true_y,
    color="green",
    linewidth=3,
    label="Ground Truth"
)

# Odometry trajectory
plt.plot(
    estimated_x,
    estimated_y,
    color="blue",
    linestyle="--",
    linewidth=2,
    label="Wheel Odometry"
)

# Starting position
plt.scatter(
    true_x[0],
    true_y[0],
    color="black",
    s=70,
    label="Start"
)

# Final positions
plt.scatter(
    true_x[-1],
    true_y[-1],
    color="green",
    s=80,
    label="True End"
)

plt.scatter(
    estimated_x[-1],
    estimated_y[-1],
    color="blue",
    s=80,
    label="Estimated End"
)

# Visualize the final position error
plt.plot(
    [true_x[-1], estimated_x[-1]],
    [true_y[-1], estimated_y[-1]],
    color="red",
    linestyle=":",
    linewidth=2,
    label="Final Position Error"
)

plt.xlabel("X position (meters)")
plt.ylabel("Y position (meters)")

plt.title(
    "PioneerNav - Ground Truth vs Wheel Odometry"
)

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    project_root / "data" / "trajectory_comparison.png",
    dpi=150
)

plt.show()
