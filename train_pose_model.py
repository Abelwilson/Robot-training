import csv

from joblib import dump
from sklearn.ensemble import RandomForestClassifier
from sklearn.model_selection import train_test_split
from sklearn.metrics import confusion_matrix

features = ["x_mm", "y_mm", "z_mm", "qw", "qx", "qy", "qz"]

with open("pose_data.csv", newline="", encoding="utf-8") as file:
    rows = list(csv.DictReader(file))

X = [[float(row[name]) for name in features] for row in rows]
y = [row["reachable"].strip().lower() == "true" for row in rows]

X_train, X_test, y_train, y_test, rows_train, rows_test = train_test_split(
    X, y, rows, test_size=0.20, random_state=42, stratify=y
)
model = RandomForestClassifier(
    n_estimators=100,
    max_depth=6,
    random_state=42,
)
model.fit(X_train, y_train)

predictions = model.predict(X_test)
print("Misclassified held-out poses:")

for row, actual, predicted in zip(rows_test, y_test, predictions):
    if actual != predicted:
        actual_label = "reachable" if actual else "not reachable"
        predicted_label = "reachable" if predicted else "not reachable"

        print(
            f"Actual: {actual_label}; model: {predicted_label}; "
            f"position mm: ({float(row['x_mm']):.1f}, "
            f"{float(row['y_mm']):.1f}, {float(row['z_mm']):.1f}); "
            f"quaternion: ({float(row['qw']):.3f}, "
            f"{float(row['qx']):.3f}, {float(row['qy']):.3f}, "
            f"{float(row['qz']):.3f})"
        )
print("Confusion matrix")
print("Rows: actual [not reachable, reachable]")
print("Columns: predicted [not reachable, reachable]")
print(confusion_matrix(y_test, predictions, labels=[False, True]))
correct = sum(actual == predicted for actual, predicted in zip(y_test, predictions))

print(f"Training poses: {len(X_train)}")
print(f"Test poses: {len(X_test)}")
print(f"Correct guesses: {correct} of {len(y_test)}")

dump(model, "pose_reachability_model_1000_80_20.joblib")
print("Saved model to pose_reachability_model_1000_80_20.joblib")