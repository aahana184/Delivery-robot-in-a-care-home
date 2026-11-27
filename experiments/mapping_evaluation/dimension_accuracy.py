
from pathlib import Path
from evaluation_config import get_config
import csv
import yaml
import numpy as np
from grid_utils import coordinate_to_index
import matplotlib.pyplot as plt

from PIL import Image


# 1. Define file paths
BASE_DIR = Path(__file__).resolve().parent

GROUND_TRUTH_FILE = BASE_DIR / "data" / "ground_truth_geometry.csv"
SLAM_YAML, RESULTS_DIR, offset_x, offset_y = get_config()





# 2. Load ground-truth geometry
with open(GROUND_TRUTH_FILE, "r") as file:
    geometry = list(csv.DictReader(file))

left_walls = [
    obj for obj in geometry
    if obj["name"].startswith("service_corridor_wall_")
]

right_walls = [
    obj for obj in geometry
    if obj["name"].startswith("resident_corridor_wall_")
]


# 3. Load SLAM map
with open(SLAM_YAML, "r") as file:
    metadata = yaml.safe_load(file)

resolution = metadata["resolution"]
origin_x, origin_y, origin_yaw = metadata["origin"]

if metadata["mode"] != "trinary":
    raise ValueError("Expected a trinary occupancy map.")

if metadata["negate"] != 0 or abs(origin_yaw) > 1e-9:
    raise ValueError("Additional coordinate handling required.")

image_path = SLAM_YAML.parent / metadata["image"]

map_data = np.array(
    Image.open(image_path).convert("L")
)

height, width = map_data.shape

if not np.isin(map_data, [0, 205, 254]).all():
    raise ValueError("Unexpected occupancy pixel values.")


# 4. Provisional coordinate alignment



world_x_min = origin_x + offset_x
world_y_min = origin_y + offset_y

x_coordinates = (
    world_x_min
    + (np.arange(width) + 0.5) * resolution
)


# 5. Select corridor measurement locations
# Measurements are spaced every 25 cm.
# Doorways and wall ends are excluded.

sample_positions = np.arange(-5.75, 6.0, 0.25)

wall_end_margin = 0.15
search_tolerance = 0.30

measurements = []


def find_wall(walls, y):

    for wall in walls:

        lower = float(wall["y_min"])
        upper = float(wall["y_max"])

        if lower + wall_end_margin <= y <= upper - wall_end_margin:
            return wall

    return None


# 6. Measure corridor width
for y in sample_positions:

    left_wall = find_wall(left_walls, y)
    right_wall = find_wall(right_walls, y)

    # Skip doorways and locations without two walls
    if left_wall is None or right_wall is None:
        continue

    actual_left = float(left_wall["x_max"])
    actual_right = float(right_wall["x_min"])

    actual_width = actual_right - actual_left
    row = height - 1 - int(
        coordinate_to_index(y, world_y_min, resolution)
    )

    result = {
        "y_position_m": float(y),
        "actual_width_m": actual_width,
        "slam_width_m": "",
        "signed_error_cm": "",
        "absolute_error_cm": "",
        "percentage_error": "",
        "status": "Not measurable"
    }

    # Skip locations outside the SLAM map
    if row < 0 or row >= height:
        measurements.append(result)
        continue

    occupied = map_data[row] == 0

    left_candidates = x_coordinates[
        occupied
        & (np.abs(x_coordinates - actual_left)
           <= search_tolerance)
    ]

    right_candidates = x_coordinates[
        occupied
        & (np.abs(x_coordinates - actual_right)
           <= search_tolerance)
    ]

    # Both walls must have been detected
    if len(left_candidates) == 0 or len(right_candidates) == 0:
        measurements.append(result)
        continue

    # Estimate the corridor-facing edges
    measured_left = np.max(left_candidates) + resolution / 2
    measured_right = np.min(right_candidates) - resolution / 2

    measured_width = measured_right - measured_left

    if measured_width <= 0:
        measurements.append(result)
        continue

    # Require a continuous free-space cross-section
    interior = (
        (x_coordinates > measured_left)
        & (x_coordinates < measured_right)
    )

    if not np.any(interior):
        measurements.append(result)
        continue

    if not np.all(map_data[row, interior] == 254):
        measurements.append(result)
        continue

    signed_error = measured_width - actual_width
    absolute_error = abs(signed_error)

    percentage_error = (
        absolute_error / actual_width * 100
    )

    result.update({
        "slam_width_m": measured_width,
        "signed_error_cm": signed_error * 100,
        "absolute_error_cm": absolute_error * 100,
        "percentage_error": percentage_error,
        "status": "Measured"
    })

    measurements.append(result)


# 7. Save individual measurements
with open(
    RESULTS_DIR / "corridor_width_measurements.csv",
    "w",
    newline=""
) as file:

    fieldnames = [
        "y_position_m",
        "actual_width_m",
        "slam_width_m",
        "signed_error_cm",
        "absolute_error_cm",
        "percentage_error",
        "status"
    ]

    writer = csv.DictWriter(file, fieldnames=fieldnames)
    writer.writeheader()
    writer.writerows(measurements)


# 8. Select valid measurements
valid = [
    result for result in measurements
    if result["status"] == "Measured"
]

print("\nPRELIMINARY DIMENSION ACCURACY")
print("-" * 50)

print(f"Eligible measurement locations: {len(measurements)}")
print(f"Successful measurements: {len(valid)}")
print(f"Unavailable measurements: {len(measurements) - len(valid)}")

if not valid:
    metrics = {
        "Eligible measurement locations": len(measurements),
        "Successful measurements": 0,
        "Measurement availability (%)": 0.0,
        "Mean actual width (m)": "N/A",
        "Mean SLAM width (m)": "N/A",
        "Mean signed error (cm)": "N/A",
        "Mean absolute error (cm)": "N/A",
        "RMSE (cm)": "N/A",
        "Maximum absolute error (cm)": "N/A",
        "Mean percentage error (%)": "N/A"
    }

    with open(
        RESULTS_DIR / "dimension_accuracy_metrics.csv",
        "w",
        newline=""
    ) as file:
        writer = csv.writer(file)
        writer.writerow(["Metric", "Value"])
        writer.writerows(metrics.items())

    for filename in [
        "corridor_width_comparison.png",
        "corridor_width_errors.png"
    ]:
        (RESULTS_DIR / filename).unlink(missing_ok=True)

    print("No valid corridor widths could be measured.")
    print("Measurement availability: 0.00%")
    print("Summary saved and outdated corridor plots removed.")

    raise SystemExit(0)

# 9. Calculate summary metrics
positions = np.array([
    result["y_position_m"] for result in valid
])

actual_widths = np.array([
    result["actual_width_m"] for result in valid
])

measured_widths = np.array([
    result["slam_width_m"] for result in valid
])

signed_errors = np.array([
    result["signed_error_cm"] for result in valid
])

absolute_errors = np.abs(signed_errors)

percentage_errors = np.array([
    result["percentage_error"] for result in valid
])

metrics = {
    "Eligible measurement locations": len(measurements),
    "Successful measurements": len(valid),
    "Measurement availability (%)": len(valid) / len(measurements) * 100,
    "Mean actual width (m)": np.mean(actual_widths),
    "Mean SLAM width (m)": np.mean(measured_widths),
    "Mean signed error (cm)": np.mean(signed_errors),
    "Mean absolute error (cm)": np.mean(absolute_errors),
    "RMSE (cm)": np.sqrt(np.mean(signed_errors ** 2)),
    "Maximum absolute error (cm)": np.max(absolute_errors),
    "Mean percentage error (%)": np.mean(percentage_errors)
}


# 10. Save summary metrics
with open(
    RESULTS_DIR / "dimension_accuracy_metrics.csv",
    "w",
    newline=""
) as file:

    writer = csv.writer(file)
    writer.writerow(["Metric", "Value"])

    for metric, value in metrics.items():
        writer.writerow([metric, round(float(value), 4)])


# 11. Plot actual and measured corridor widths
fig, ax = plt.subplots(figsize=(10, 6))

ax.scatter(
    positions,
    actual_widths,
    color="#39977C",
    marker="_",
    s=200,
    label="Ground-truth width"
)

ax.scatter(
    positions,
    measured_widths,
    color="#5688C7",
    label="SLAM width"
)

ax.set_xlabel("Corridor Y position (m)")
ax.set_ylabel("Corridor width (m)")
ax.set_title("Preliminary Corridor Width Accuracy")
ax.legend()
ax.grid(alpha=0.3)

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "corridor_width_comparison.png",
    dpi=300
)

plt.close()


# 12. Plot signed measurement errors
fig, ax = plt.subplots(figsize=(10, 6))

ax.bar(
    positions,
    signed_errors,
    width=0.18,
    color="#5688C7"
)

ax.axhline(
    0,
    color="black",
    linestyle="--",
    label="Zero error"
)

ax.set_xlabel("Corridor Y position (m)")
ax.set_ylabel("Signed width error (cm)")
ax.set_title("Preliminary Corridor Width Errors")
ax.legend()
ax.grid(axis="y", alpha=0.3)

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "corridor_width_errors.png",
    dpi=300
)

plt.close()


# 13. Display summary
print()

for metric, value in metrics.items():
    print(f"{metric}: {value:.2f}")

print("\nResults saved successfully.")
print(f"Output directory: {RESULTS_DIR}")
