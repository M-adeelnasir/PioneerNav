
import csv
from pathlib import Path


class TrajectoryLogger:

    def __init__(self,filename="trajectory.csv"):

        project_root = Path(__file__).resolve().parents[2]

        self.data_directory = project_root / "data"

        self.data_directory.mkdir(
            parents=True,
            exist_ok=True
        )

        self.file_path = (
            self.data_directory / filename
        )

        self.file = self.file_path.open(
            "w",
            newline="",
            encoding="utf-8"
        )

        self.writer = csv.writer(self.file)

        self.writer.writerow([
            "time",
            "x",
            "y",
            "theta",
            "true_x",
            "true_y",
            "true_theta"
        ])

    def log(self, time, estimated_pose, true_pose):

        self.writer.writerow([
            time,
            *estimated_pose,
            *true_pose
        ])

        self.file.flush()

    def close(self):

        self.file.close()
