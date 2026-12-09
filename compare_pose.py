from joblib import load
from robot_api import Robot

position = [11.455673266483018, -24.46880243879116, 916.1322576510879]
quaternion = [0.05350695760760836, -0.9014785878900006, -0.4215428733738188, 0.08231018752969002]

model = load("pose_reachability_model_1000_80_20.joblib")
model_guess = bool(model.predict([position + quaternion])[0])
probabilities = model.predict_proba([position + quaternion])[0]
prob_by_class = dict(zip(model.classes_, probabilities))
print(f"Model score for reachable: {prob_by_class[True]:.3f}")

with Robot() as robot:
    controller_result = robot.reachable(
        position, quaternion, tool="bent"
    )

print("Model guess:      ", model_guess)
print("Controller answer:", controller_result.reachable)
print("Controller reason:", controller_result.reason)