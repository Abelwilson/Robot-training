import csv

from robot_api import Robot, random_poses

SAMPLES = 1000
TOOL = "bent"

# These random poses use the area measured for your robot during setup.
poses = random_poses(SAMPLES, orient="down_cone", seed=43)

fieldnames = [
    "x_mm", "y_mm", "z_mm",
    "qw", "qx", "qy", "qz",
    "reachable", "reason", "n_configs",
]

with open("pose_data.csv", "w", newline="", encoding="utf-8") as file:
    writer = csv.DictWriter(file, fieldnames=fieldnames)
    writer.writeheader()

    reachable_count = 0

    with Robot() as robot:
        for i, pose in enumerate(poses.itertuples(index=False), start=1):
            result = robot.reachable(
                [pose.x, pose.y, pose.z],
                [pose.qw, pose.qx, pose.qy, pose.qz],
                tool=TOOL,
            )

            if result.reachable:
                reachable_count += 1

            writer.writerow({
                "x_mm": pose.x,
                "y_mm": pose.y,
                "z_mm": pose.z,
                "qw": pose.qw,
                "qx": pose.qx,
                "qy": pose.qy,
                "qz": pose.qz,
                "reachable": result.reachable,
                "reason": result.reason,
                "n_configs": result.n_configs,
            })
            file.flush()

            if i % 25 == 0:
                print(f"Checked {i}/{SAMPLES} poses")

print(f"Finished: {reachable_count} reachable, "
      f"{SAMPLES - reachable_count} not reachable")
print("Results are in pose_data.csv")