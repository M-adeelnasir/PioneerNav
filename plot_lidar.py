
import csv
import math

from pathlib import Path
import matplotlib.pyplot as plt


data_path = Path(__file__).resolve().parent / "data"

angles = []
ranges = []

points_x = []
points_y = []


with (data_path / "lidar_scan.csv").open(
    "r",
    encoding="utf-8"
) as file:

    reader = csv.DictReader(file)

    for row in reader:

        angle = float(row["angle"])
        distance = float(row["range"])

        if not math.isfinite(distance):
            continue

        angles.append(math.degrees(angle))
        ranges.append(distance)

        # Convert polar coordinates to Cartesian
        x = distance * math.cos(angle)
        y = distance * math.sin(angle)

        points_x.append(x)
        points_y.append(y)


# Graph 1: Range measurements
plt.figure(figsize=(10, 5))

plt.scatter(angles, ranges, s=8)

plt.xlabel("Approximate beam angle (degrees)")
plt.ylabel("Distance (m)")
plt.title("LiDAR Range Measurements")

plt.grid(True)
plt.tight_layout()

plt.savefig(
    data_path / "lidar_ranges.png",
    dpi=150
)


# Graph 2: Approximate Cartesian scan
plt.figure(figsize=(8, 8))

plt.scatter(
    points_x,
    points_y,
    s=8,
    label="Detected surfaces"
)

plt.scatter(
    0, 0,
    color="red",
    s=100,
    label="LiDAR origin"
)

plt.arrow(
    0, 0, 0.3, 0,
    head_width=0.1,
    color="red"
)

plt.xlabel("Forward distance X (m)")
plt.ylabel("Lateral distance Y (m)")
plt.title("PioneerNav - 2D LiDAR Scan")

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    data_path / "lidar_scan.png",
    dpi=150
)

plt.show()
