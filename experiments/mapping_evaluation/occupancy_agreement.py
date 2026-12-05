
from pathlib import Path
from evaluation_config import get_config
import csv
import yaml
import numpy as np
from grid_utils import aligned_cells
import sys
import matplotlib.pyplot as plt

from PIL import Image
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

# The obstacle test is shared with the autonomous mapping evaluation
# so both evaluations treat wall edges in the same way.
sys.path.append(
    str(Path(__file__).resolve().parent.parent
        / "autonomous_mapping_evaluation")
)

from ground_truth_grid import classify_obstacles


# 1. Define file paths
BASE_DIR = Path(__file__).resolve().parent

GROUND_TRUTH_FILE = BASE_DIR / "data" / "ground_truth_geometry.csv"
SLAM_YAML, RESULTS_DIR, offset_x, offset_y = get_config()





# 2. Load ground-truth geometry
with open(GROUND_TRUTH_FILE, "r") as file:
    geometry = list(csv.DictReader(file))


# 3. Load SLAM occupancy map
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



slam_x_min = origin_x + offset_x
slam_y_min = origin_y + offset_y


# 5. Create reference grid
# Include external walls in the evaluation.

x_min, x_max = -5.1, 5.1
y_min, y_max = -6.15, 6.15

# Score the SLAM map on its own cells. Each cell is used once, at
# its own centre. Cells of the care home that lie outside the saved
# map are kept as unknown.

slam_col_index, x = aligned_cells(
    x_min, x_max, slam_x_min, resolution
)

slam_row_index, y = aligned_cells(
    y_min, y_max, slam_y_min, resolution
)

X, Y = np.meshgrid(x, y)

slam_cols, slam_rows = np.meshgrid(
    slam_col_index,
    height - 1 - slam_row_index
)

# Outer edges of the evaluated cells, used when plotting
plot_extent = [
    x[0] - resolution / 2,
    x[-1] + resolution / 2,
    y[0] - resolution / 2,
    y[-1] + resolution / 2
]


# 6. Create ground-truth occupancy grid
# A cell is occupied when its centre is inside an obstacle. The
# lower edges count as inside and the upper edges as outside, so a
# 15 cm wall is always exactly three cells thick.

ground_truth_occupied = classify_obstacles(X, Y, geometry)

ground_truth_free = ~ground_truth_occupied


inside_slam = (
    (slam_cols >= 0)
    & (slam_cols < width)
    & (slam_rows >= 0)
    & (slam_rows < height)
)

reference_occupancy = np.full(
    X.shape, 205, dtype=np.uint8
)

reference_occupancy[inside_slam] = map_data[
    slam_rows[inside_slam],
    slam_cols[inside_slam]
]


# 8. Identify SLAM classifications
slam_occupied = reference_occupancy == 0
slam_free = reference_occupancy == 254
slam_unknown = reference_occupancy == 205

known = ~slam_unknown


# 9. Calculate classification agreement
true_positive = (
    ground_truth_occupied & slam_occupied
)

false_positive = (
    ground_truth_free & slam_occupied
)

false_negative = (
    ground_truth_occupied & slam_free
)

true_negative = (
    ground_truth_free & slam_free
)

TP = int(np.sum(true_positive))
FP = int(np.sum(false_positive))
FN = int(np.sum(false_negative))
TN = int(np.sum(true_negative))

total_known = TP + FP + FN + TN

assert total_known == np.sum(known)


# 10. Calculate evaluation metrics
def safe_divide(numerator, denominator):
    if denominator == 0:
        return float("nan")
    return numerator / denominator


occupied_iou = safe_divide(
    TP, TP + FP + FN
)

free_iou = safe_divide(
    TN, TN + FP + FN
)

mean_iou = (occupied_iou + free_iou) / 2

accuracy = safe_divide(
    TP + TN, total_known
)

precision = safe_divide(
    TP, TP + FP
)

recall = safe_divide(
    TP, TP + FN
)

metrics = {
    "True positive cells": TP,
    "False positive cells": FP,
    "False negative cells": FN,
    "True negative cells": TN,
    "Total evaluated cells": total_known,
    "Unknown cells excluded": int(np.sum(slam_unknown)),
    "Occupied-space IoU": occupied_iou,
    "Free-space IoU": free_iou,
    "Mean IoU": mean_iou,
    "Classification accuracy (%)": accuracy * 100,
    "Occupied-space precision (%)": precision * 100,
    "Occupied-space recall (%)": recall * 100
}


# 11. Save numerical results
with open(
    RESULTS_DIR / "occupancy_agreement_metrics.csv",
    "w",
    newline=""
) as file:

    writer = csv.writer(file)
    writer.writerow(["Metric", "Value"])

    for metric, value in metrics.items():
        writer.writerow([metric, round(float(value), 4)])


# 12. Generate spatial classification map
# 0 = unknown
# 1 = true negative
# 2 = true positive
# 3 = false positive
# 4 = false negative

classification_map = np.zeros(X.shape, dtype=int)

classification_map[true_negative] = 1
classification_map[true_positive] = 2
classification_map[false_positive] = 3
classification_map[false_negative] = 4

colours = [
    "#B8B8B8",
    "#BCE5D5",
    "#303030",
    "#D9534F",
    "#E9A23B"
]

cmap = ListedColormap(colours)

fig, ax = plt.subplots(figsize=(9, 11))

ax.imshow(
    classification_map,
    cmap=cmap,
    vmin=0,
    vmax=4,
    origin="lower",
    extent=plot_extent,
    interpolation="nearest"
)

ax.set_title("Preliminary Occupancy Agreement")
ax.set_xlabel("World X position (m)")
ax.set_ylabel("World Y position (m)")
ax.set_aspect("equal")

legend_labels = [
    "Unknown",
    "Correct free space",
    "Correct occupied space",
    "False obstacle",
    "Missed obstacle"
]

legend_elements = [
    Patch(facecolor=colour, label=label)
    for colour, label in zip(colours, legend_labels)
]

ax.legend(
    handles=legend_elements,
    loc="upper center",
    bbox_to_anchor=(0.5, -0.08),
    ncol=2
)

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "occupancy_classification_map.png",
    dpi=300,
    bbox_inches="tight"
)

plt.close()


# 13. Generate confusion matrix
matrix = np.array([
    [TN, FP],
    [FN, TP]
])

fig, ax = plt.subplots(figsize=(7, 6))

im = ax.imshow(matrix, cmap="Blues")

for i in range(2):
    for j in range(2):

        colour = (
            "white"
            if matrix[i, j] > matrix.max() / 2
            else "black"
        )

        ax.text(
            j, i,
            f"{matrix[i, j]:,}",
            ha="center",
            va="center",
            fontsize=15,
            color=colour
        )

ax.set_xticks([0, 1])
ax.set_yticks([0, 1])

ax.set_xticklabels(["Free", "Occupied"])
ax.set_yticklabels(["Free", "Occupied"])

ax.set_xlabel("SLAM classification")
ax.set_ylabel("Ground-truth classification")
ax.set_title("Preliminary Occupancy Confusion Matrix")

fig.colorbar(im, ax=ax, label="Number of cells")

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "occupancy_confusion_matrix.png",
    dpi=300
)

plt.close()


# 14. Generate IoU comparison graph
fig, ax = plt.subplots(figsize=(8, 6))

labels = [
    "Occupied-space IoU",
    "Free-space IoU",
    "Mean IoU"
]

values = [
    occupied_iou,
    free_iou,
    mean_iou
]

bars = ax.bar(
    labels,
    values,
    color=["#5688C7", "#39977C", "#8265B5"],
    width=0.55
)

for bar, value in zip(bars, values):

    if np.isfinite(value):
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            value + 0.02,
            f"{value:.3f}",
            ha="center"
        )

ax.set_ylim(0, 1.1)
ax.set_ylabel("Intersection over Union")
ax.set_title("Preliminary Occupancy IoU")
ax.grid(axis="y", alpha=0.2)

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "occupancy_iou.png",
    dpi=300
)

plt.close()


# 15. Display results
print("\nPRELIMINARY OCCUPANCY AGREEMENT")
print("-" * 50)

for metric, value in metrics.items():

    if isinstance(value, int):
        print(f"{metric}: {value:,}")
    else:
        print(f"{metric}: {value:.4f}")

print("\nResults saved successfully.")
print(f"Output directory: {RESULTS_DIR}")
