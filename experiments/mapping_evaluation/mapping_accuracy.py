
from pathlib import Path
from evaluation_config import get_config
import csv
import yaml
import numpy as np
import matplotlib.pyplot as plt

from PIL import Image


# 1. Define file paths
BASE_DIR = Path(__file__).resolve().parent

GROUND_TRUTH_FILE = BASE_DIR / "data" / "ground_truth_geometry.csv"
SLAM_YAML, RESULTS_DIR, offset_x, offset_y = get_config()





# 2. Load ground-truth geometry
with open(GROUND_TRUTH_FILE, "r") as file:
    geometry = list(csv.DictReader(file))


# 3. Load SLAM map metadata
with open(SLAM_YAML, "r") as file:
    metadata = yaml.safe_load(file)

resolution = metadata["resolution"]
origin_x, origin_y, origin_yaw = metadata["origin"]

if metadata["mode"] != "trinary":
    raise ValueError("Expected a trinary occupancy map.")

if metadata["negate"] != 0 or abs(origin_yaw) > 1e-9:
    raise ValueError("Additional coordinate transformation required.")


# 4. Load occupancy grid
image_path = SLAM_YAML.parent / metadata["image"]

map_data = np.array(
    Image.open(image_path).convert("L")
)

height, width = map_data.shape

if not np.isin(map_data, [0, 205, 254]).all():
    raise ValueError("Unexpected occupancy pixel values.")


# 5. Extract occupied cells
occupied_rows, occupied_cols = np.where(map_data == 0)

if len(occupied_rows) == 0:
    raise ValueError("No occupied cells found.")


# 6. Convert pixels into physical coordinates
# Provisional alignment using the initial robot spawn.




x_coords = (
    origin_x
    + (occupied_cols + 0.5) * resolution
    + offset_x
)

y_coords = (
    origin_y
    + (height - occupied_rows - 0.5) * resolution
    + offset_y
)


# 7. Calculate distance to a rectangular obstacle surface
def distance_to_surface(x, y, obj):

    x_min = float(obj["x_min"])
    x_max = float(obj["x_max"])
    y_min = float(obj["y_min"])
    y_max = float(obj["y_max"])

    dx = np.maximum(
        np.maximum(x_min - x, x - x_max), 0
    )

    dy = np.maximum(
        np.maximum(y_min - y, y - y_max), 0
    )

    outside_distance = np.sqrt(dx**2 + dy**2)

    inside = (
        (x >= x_min)
        & (x <= x_max)
        & (y >= y_min)
        & (y <= y_max)
    )

    inside_distance = np.minimum.reduce([
        x - x_min,
        x_max - x,
        y - y_min,
        y_max - y
    ])

    return np.where(
        inside,
        inside_distance,
        outside_distance
    )


# 8. Find nearest ground-truth obstacle
all_distances = np.array([
    distance_to_surface(x_coords, y_coords, obj)
    for obj in geometry
])

nearest_indices = np.argmin(all_distances, axis=0)

errors = np.min(all_distances, axis=0)

# Convert metres to centimetres
errors_cm = errors * 100


# 9. Calculate quantitative metrics
metrics = {
    "Occupied cells": len(errors_cm),
    "Mean error (cm)": np.mean(errors_cm),
    "Median error (cm)": np.median(errors_cm),
    "RMSE (cm)": np.sqrt(np.mean(errors_cm**2)),
    "Standard deviation (cm)": np.std(errors_cm),
    "Maximum error (cm)": np.max(errors_cm),
    "Within 5 cm (%)": np.mean(errors_cm <= 5) * 100,
    "Within 10 cm (%)": np.mean(errors_cm <= 10) * 100,
    "Within 15 cm (%)": np.mean(errors_cm <= 15) * 100
}


# 10. Save summary metrics
summary_file = RESULTS_DIR / "mapping_accuracy_metrics.csv"

with open(summary_file, "w", newline="") as file:

    writer = csv.writer(file)
    writer.writerow(["Metric", "Value"])

    for metric, value in metrics.items():
        writer.writerow([metric, round(float(value), 4)])


# 11. Save individual occupied-cell errors
cell_file = RESULTS_DIR / "occupied_cell_errors.csv"

with open(cell_file, "w", newline="") as file:

    writer = csv.writer(file)

    writer.writerow([
        "x_world_m",
        "y_world_m",
        "nearest_object",
        "category",
        "error_cm"
    ])

    for i, error in enumerate(errors_cm):

        obj = geometry[nearest_indices[i]]

        writer.writerow([
            x_coords[i],
            y_coords[i],
            obj["name"],
            obj["category"],
            error
        ])


# 12. Generate error distribution histogram
fig, ax = plt.subplots(figsize=(9, 6))

ax.hist(
    errors_cm,
    bins=40,
    color="#4472C4",
    edgecolor="white"
)

ax.axvline(
    metrics["Mean error (cm)"],
    color="red",
    linestyle="--",
    label="Mean error"
)

ax.axvline(
    metrics["Median error (cm)"],
    color="green",
    linestyle="--",
    label="Median error"
)

ax.set_title("Preliminary Mapping Error Distribution")
ax.set_xlabel("Distance to nearest obstacle surface (cm)")
ax.set_ylabel("Number of occupied cells")

ax.legend()
ax.grid(axis="y", alpha=0.2)

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "mapping_error_distribution.png",
    dpi=300
)

plt.close()


# 13. Generate spatial error map
fig, ax = plt.subplots(figsize=(9, 10))

scatter = ax.scatter(
    x_coords,
    y_coords,
    c=errors_cm,
    cmap="viridis",
    s=10
)

colourbar = plt.colorbar(scatter, ax=ax)
colourbar.set_label("Mapping error (cm)")

ax.set_title("Spatial Distribution of Mapping Errors")
ax.set_xlabel("World X position (m)")
ax.set_ylabel("World Y position (m)")
ax.set_aspect("equal")
ax.grid(alpha=0.15)

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "spatial_mapping_errors.png",
    dpi=300
)

plt.close()


# 14. Display results
print("\nPRELIMINARY MAPPING ACCURACY")
print("-" * 45)

for metric, value in metrics.items():
    print(f"{metric}: {value:.2f}")

print("\nResults saved successfully.")
print(f"Output directory: {RESULTS_DIR}")
