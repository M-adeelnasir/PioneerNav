
import csv
from pathlib import Path


class TrajectoryLogger:

    def __init__(self):

        # Locate the root of our PioneerNav project
        project_root = Path(__file__).resolve().parents[2]

        self.data_directory = project_root / "data"

        self.data_directory.mkdir(
            parents=True,
            exist_ok=True
        )

        self.file_path = (
            self.data_directory / "trajectory.csv"
        )

        self.file = self.file_path.open(
            "w",
            newline="",
            encoding="utf-8"
        )

        self.writer = csv.writer(self.file)

        # Write CSV column names
        self.writer.writerow([
            "time",
            "x",
            "y",
            "theta"
        ])

    def log(self, time, x, y, theta):

        self.writer.writerow([
            time,
            x,
            y,
            theta
        ])

        self.file.flush()

    def close(self):

        self.file.close()
