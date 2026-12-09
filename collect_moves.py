import csv
import random

from robot_api import Robot

SPEEDS = ("v100", "v200", "v500", "v1000",
          "v2000", "v3000", "v5000", "v7000")
LOADS_KG = (0.0, 2.0, 4.0)
MOVES_PER_CONDITION = 20

rng = random.Random(43)

fieldnames = (
    ["attempt"]
    + [f"start_j{i}_deg" for i in range(1, 7)]
    + [f"end_j{i}_deg" for i in range(1, 7)]
    + ["speed", "load_kg", "tcp_distance_mm", "move_time_s"]
)

total_attempts = 0
total_successes = 0

with open("move_data.csv", "w", newline="", encoding="utf-8") as file:
    writer = csv.DictWriter(file, fieldnames=fieldnames)
    writer.writeheader()

    with Robot() as robot:
        limits = robot.joint_limits()

        def random_position():
            return [
                rng.uniform(
                    low + 0.25 * (high - low),
                    high - 0.25 * (high - low)
                )
                for low, high in limits
            ]

        for speed in SPEEDS:
            for load_kg in LOADS_KG:
                condition_successes = 0
                print(f"\nSpeed: {speed}, load: {load_kg} kg")

                for move_number in range(1, MOVES_PER_CONDITION + 1):
                    total_attempts += 1
                    start = random_position()
                    end = random_position()

                    result = robot.move_and_time(
                        start, end, speed=speed, load_kg=load_kg
                    )

                    if result.ok:
                        row = {
                            "attempt": total_attempts,
                            "speed": speed,
                            "load_kg": load_kg,
                            "tcp_distance_mm": result.d_tcp,
                            "move_time_s": result.t_meas,
                        }
                        row.update({
                            f"start_j{i}_deg": angle
                            for i, angle in enumerate(start, start=1)
                        })
                        row.update({
                            f"end_j{i}_deg": angle
                            for i, angle in enumerate(end, start=1)
                        })
                        writer.writerow(row)
                        file.flush()

                        total_successes += 1
                        condition_successes += 1
                        print(
                            f"  Move {move_number}/{MOVES_PER_CONDITION}: "
                            f"{result.t_meas:.3f} s"
                        )
                    else:
                        print(
                            f"  Move {move_number}/{MOVES_PER_CONDITION} "
                            f"failed: {result.error}"
                        )

                print(
                    f"  Successful for this speed/load: "
                    f"{condition_successes}/{MOVES_PER_CONDITION}"
                )

print(f"\nFinished: {total_successes} successful moves "
      f"out of {total_attempts} attempts.")
print("Results are in move_data.csv")