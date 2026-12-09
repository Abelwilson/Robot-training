import math
from joblib import load
from robot_api import Robot

speed_mm_s = {
    "v100": 100.0,
    "v200": 200.0,
    "v500": 500.0,
    "v1000": 1000.0,
    "v2000": 2000.0,
    "v3000": 3000.0,
    "v5000": 5000.0,
    "v7000": 7000.0,
    "vmax": 7000.0,
}

start = [
    float(input(f"Start joint {i} angle in degrees: "))
    for i in range(1, 7)
]

end = [
    float(input(f"End joint {i} angle in degrees: "))
    for i in range(1, 7)
]

speed = input("Speed (example v1000): ").strip()
load_kg = float(input("Load in kg (0 to 4.25): "))

if speed not in speed_mm_s:
    raise ValueError("Enter one of the speed values listed in the script.")

if not 0 <= load_kg <= 4.25:
    raise ValueError("Load must be between 0 and 4.25 kg.")

with Robot() as robot:
    start_tcp = robot.forward(start)
    end_tcp = robot.forward(end)

tcp_distance_mm = math.dist(start_tcp.position, end_tcp.position)

inputs = (
    start
    + end
    + [
        speed_mm_s[speed],
        load_kg,
        tcp_distance_mm,
    ]
)

model = load("move_time_model.joblib")
predicted_time = model.predict([inputs])[0]

print(f"TCP distance: {tcp_distance_mm:.3f} mm")
print(f"Predicted move time: {predicted_time:.3f} seconds")