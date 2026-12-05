
import csv
import math

from pathlib import Path
from statistics import mean

import matplotlib.pyplot as plt


data_path = (
    Path(__file__).resolve().parent / "data"
)


def load_trajectory(filename):

    with (data_path / filename).open(
        "r",
        encoding="utf-8"
    ) as file:

        return [
            {
                key: float(value)
                for key, value in row.items()
            }
            for row in csv.DictReader(file)
        ]


def calculate_errors(trajectory):

    return [
        math.hypot(
            row["x"] - row["true_x"],
            row["y"] - row["true_y"]
        )
        for row in trajectory
    ]


def calculate_rmse(errors):

    return math.sqrt(
        mean(error ** 2 for error in errors)
    )


clean = load_trajectory("trajectory.csv")

noisy = load_trajectory(
    "noisy_trajectory.csv"
)

if not clean or not noisy:
    raise ValueError("Missing trajectory data")

if [r["time"] for r in clean] != [
    r["time"] for r in noisy
]:
    raise ValueError("Trajectories are not synchronized")


clean_errors = calculate_errors(clean)

noisy_errors = calculate_errors(noisy)


clean_rmse = calculate_rmse(clean_errors)

noisy_rmse = calculate_rmse(noisy_errors)


print("===== NOISE EXPERIMENT =====")

print(
    f"Clean odometry MAE: "
    f"{mean(clean_errors):.4f} m"
)

print(
    f"Noisy odometry MAE: "
    f"{mean(noisy_errors):.4f} m"
)

print(
    f"Clean odometry RMSE: {clean_rmse:.4f} m"
)

print(
    f"Noisy odometry RMSE: {noisy_rmse:.4f} m"
)


# Plot 1: Compare robot trajectories
plt.figure(figsize=(10, 8))

plt.plot(
    [row["true_x"] for row in clean],
    [row["true_y"] for row in clean],
    label="Ground Truth",
    color="green",
    linewidth=3
)

plt.plot(
    [row["x"] for row in clean],
    [row["y"] for row in clean],
    label="Clean Odometry",
    color="blue",
    linestyle="--"
)

plt.plot(
    [row["x"] for row in noisy],
    [row["y"] for row in noisy],
    label="Noisy Odometry",
    color="orange",
    linestyle="--"
)

plt.xlabel("X position (m)")
plt.ylabel("Y position (m)")
plt.title("Effect of Encoder Measurement Noise")

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    data_path / "noise_comparison.png",
    dpi=150
)


# Plot 2: Compare position errors
plt.figure(figsize=(10, 5))

plt.plot(
    [row["time"] for row in clean],
    clean_errors,
    label="Clean Odometry Error"
)

plt.plot(
    [row["time"] for row in noisy],
    noisy_errors,
    label="Noisy Odometry Error"
)

plt.xlabel("Simulation time (s)")
plt.ylabel("Position error (m)")
plt.title("Localization Error with Encoder Noise")

plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    data_path / "noise_error_comparison.png",
    dpi=150
)

plt.show()
