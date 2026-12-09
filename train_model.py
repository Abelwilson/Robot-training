import csv

from joblib import dump
from sklearn.ensemble import RandomForestRegressor
from sklearn.metrics import mean_absolute_error
from sklearn.model_selection import train_test_split, StratifiedKFold, cross_val_score

features = (
    [f"start_j{i}_deg" for i in range(1, 7)]
    + [f"end_j{i}_deg" for i in range(1, 7)]
)

with open("move_data.csv", newline="", encoding="utf-8") as file:
    rows = list(csv.DictReader(file))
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

X = [
    [float(row[name]) for name in features]
    + [
        speed_mm_s[row["speed"]],
        float(row["load_kg"]),
        float(row["tcp_distance_mm"]),
    ]
    for row in rows
]
y = [float(row["move_time_s"]) for row in rows]
conditions = [(row["speed"], float(row["load_kg"])) for row in rows]
strata = [f"{speed}_{load:g}" for speed, load in conditions]

X_train, X_test, y_train, y_test, conditions_train, conditions_test = train_test_split(
    X, y, conditions, test_size=0.25, random_state=42, stratify=strata
)

model = RandomForestRegressor(
    n_estimators=100,
    max_depth=8,
    random_state=42,
)
cv = StratifiedKFold(n_splits=5, shuffle=True, random_state=42)

cv_scores = cross_val_score(
    model,
    X,
    y,
    cv=cv.split(X, strata),
    scoring="neg_mean_absolute_error",
)
cv_errors = -cv_scores

print("\nFive-fold cross-validation:")
for fold_number, error in enumerate(cv_errors, start=1):
    print(f" Fold {fold_number}: {error:.3f} seconds")

mean_cv_error = sum(cv_errors) / len(cv_errors)
print(f"Mean cross-validation error: {mean_cv_error:.3f} seconds")
model.fit(X_train, y_train)

predictions = model.predict(X_test)
condition_errors = {}

for condition, actual, predicted in zip(
    conditions_test, y_test, predictions
):
    condition_errors.setdefault(condition, []).append(
        abs(actual - predicted)
    )

print("\nAverage error by speed and load:")
for (speed, load_kg), errors in sorted(condition_errors.items()):
    average_error = sum(errors) / len(errors)
    print(
        f"{speed}, {load_kg:g} kg: {average_error:.3f} s "
        f"({len(errors)} test moves)"
    )
print(f"Training records: {len(X_train)}")
print(f"Test records: {len(X_test)}")
print(f"Average test error: {mean_absolute_error(y_test, predictions):.3f} seconds")

for actual, predicted in zip(y_test, predictions):
    print(f"Actual: {actual:.3f}s | Predicted: {predicted:.3f}s")

model.fit(X, y)
print(f"Final model fitted using all {len(X)} records.")
dump(model, "move_time_model.joblib")
print("Saved model to move_time_model.joblib")

