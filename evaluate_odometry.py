
import csv
import math
from pathlib import Path
from statistics import mean

import matplotlib.pyplot as plt


project_root = Path(__file__).resolve().parent

data_path = project_root / "data"

file_path = data_path / "trajectory.csv"

times = []

position_errors = []
orientation_errors = []


def normalize_angle(angle):

    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def calculate_metrics(errors):

    mae = mean(abs(error) for error in errors)

    mse = mean(error ** 2 for error in errors)

    rmse = math.sqrt(mse)

    return {
        "mae": mae,
        "mse": mse,
        "rmse": rmse,
        "max_error": max(abs(e) for e in errors),
        "final_error": abs(errors[-1])
    }


# Step 1: Read recorded trajectory data
with file_path.open("r", encoding="utf-8") as file:

    reader = csv.DictReader(file)

    required_columns = {
        "time", "x", "y", "theta",
        "true_x", "true_y", "true_theta"
    }

    if not required_columns.issubset(
        reader.fieldnames or []
    ):
        raise ValueError(
            "CSV must contain both odometry "
            "and ground truth measurements."
        )

    for row in reader:

        time = float(row["time"])

        x = float(row["x"])
        y = float(row["y"])
        theta = float(row["theta"])

        true_x = float(row["true_x"])
        true_y = float(row["true_y"])
        true_theta = float(row["true_theta"])

        # Reject invalid numerical measurements
        if not all(math.isfinite(value) for value in [
            time, x, y, theta,
            true_x, true_y, true_theta
        ]):
            raise ValueError("Invalid trajectory measurement")

        # Step 2: Calculate position error
        error_x = x - true_x
        error_y = y - true_y

        position_error = math.hypot(
            error_x,
            error_y
        )

        # Step 3: Calculate orientation error
        orientation_error = normalize_angle(
            theta - true_theta
        )

        # Store angular error in degrees
        orientation_error = math.degrees(
            orientation_error
        )

        times.append(time)

        position_errors.append(position_error)

        orientation_errors.append(orientation_error)


if not times:
    raise ValueError("No trajectory data available")


# Step 4: Calculate evaluation metrics
position_metrics = calculate_metrics(
    position_errors
)

orientation_metrics = calculate_metrics(
    orientation_errors
)


# Step 5: Display results
print("\n===== ODOMETRY EVALUATION =====")

print(f"Total measurements: {len(times)}")

print(f"Duration: {times[-1] - times[0]:.2f} s")


print("\n--- Position Error ---")

print(f"MAE: {position_metrics['mae']:.4f} m")

print(f"MSE: {position_metrics['mse']:.6f} m^2")

print(f"RMSE: {position_metrics['rmse']:.4f} m")

print(
    f"Maximum error: "
    f"{position_metrics['max_error']:.4f} m"
)

print(
    f"Final error: "
    f"{position_metrics['final_error']:.4f} m"
)


print("\n--- Orientation Error ---")

print(
    f"MAE: "
    f"{orientation_metrics['mae']:.4f} degrees"
)

print(
    f"RMSE: "
    f"{orientation_metrics['rmse']:.4f} degrees"
)

print(
    f"Maximum error: "
    f"{orientation_metrics['max_error']:.4f} degrees"
)

print(
    f"Final error: "
    f"{orientation_metrics['final_error']:.4f} degrees"
)


# Step 6: Visualize position error
plt.figure(figsize=(10, 5))

plt.plot(
    times,
    position_errors,
    label="Position Error"
)

plt.axhline(
    position_metrics["rmse"],
    linestyle="--",
    label="Position RMSE"
)

plt.xlabel("Simulation Time (s)")
plt.ylabel("Position Error (m)")
plt.title("PioneerNav - Position Estimation Error")

plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    data_path / "position_error.png",
    dpi=150
)


# Step 7: Visualize orientation error
plt.figure(figsize=(10, 5))

plt.plot(
    times,
    [abs(error) for error in orientation_errors],
    label="Absolute Orientation Error"
)

plt.axhline(
    orientation_metrics["rmse"],
    linestyle="--",
    label="Orientation RMSE"
)

plt.xlabel("Simulation Time (s)")
plt.ylabel("Orientation Error (degrees)")
plt.title("PioneerNav - Orientation Estimation Error")

plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    data_path / "orientation_error.png",
    dpi=150
)

plt.show()
