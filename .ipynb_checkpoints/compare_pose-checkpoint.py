from joblib import load
from robot_api import Robot

position = [500, 0, 400]
quaternion = [0, 0, 1, 0]

model = load("pose_reachability_model.joblib")
model_guess = bool(model.predict([position + quaternion])[0])

with Robot() as robot:
    controller_result = robot.reachable(
        position, quaternion, tool="bent"
    )

print("Model guess:      ", model_guess)
print("Controller answer:", controller_result.reachable)
print("Controller reason:", controller_result.reason)