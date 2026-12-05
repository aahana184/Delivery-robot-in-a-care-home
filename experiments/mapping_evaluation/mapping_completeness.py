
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


# 3. Load SLAM metadata and occupancy grid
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


# 5. Define the interior of the care home
# Boundaries correspond to the inner faces
# of the external ground-truth walls.

x_min = -4.95
x_max = 4.95

y_min = -6.0
y_max = 6.0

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


# 6. Identify ground-truth obstacles
# A cell is an obstacle when its centre is inside one. The lower
# edges count as inside and the upper edges as outside.

obstacle_mask = classify_obstacles(X, Y, geometry)


# Reference floor excludes walls, beds and counters
reference_free = ~obstacle_mask


inside_slam = (
    (slam_cols >= 0)
    & (slam_cols < width)
    & (slam_rows >= 0)
    & (slam_rows < height)
)


# 8. Identify observed and unexplored areas
# 205 = unknown
# 254 = free
# 0 = occupied

reference_occupancy = np.full(
    X.shape, 205, dtype=np.uint8
)

reference_occupancy[inside_slam] = map_data[
    slam_rows[inside_slam],
    slam_cols[inside_slam]
]

observed = reference_free & (
    reference_occupancy != 205
)

unexplored = reference_free & (
    reference_occupancy == 205
)


# 9. Calculate mapping completeness
cell_area = resolution ** 2

total_area = np.sum(reference_free) * cell_area
observed_area = np.sum(observed) * cell_area
unexplored_area = np.sum(unexplored) * cell_area

completeness = observed_area / total_area * 100
unexplored_percentage = unexplored_area / total_area * 100

metrics = {
    "Total reference floor area (m2)": total_area,
    "Observed floor area (m2)": observed_area,
    "Unexplored floor area (m2)": unexplored_area,
    "Mapping completeness (%)": completeness,
    "Unexplored environment (%)": unexplored_percentage
}


# 10. Save numerical results
with open(
    RESULTS_DIR / "mapping_completeness_metrics.csv",
    "w",
    newline=""
) as file:

    writer = csv.writer(file)
    writer.writerow(["Metric", "Value"])

    for metric, value in metrics.items():
        writer.writerow([metric, round(float(value), 4)])


# 11. Generate spatial coverage map
# 0 = ground-truth obstacle
# 1 = unexplored reference floor
# 2 = observed reference floor

coverage_map = np.zeros(X.shape, dtype=int)

coverage_map[unexplored] = 1
coverage_map[observed] = 2

cmap = ListedColormap([
    "#303030",
    "#B8B8B8",
    "#39977C"
])

fig, ax = plt.subplots(figsize=(9, 11))

ax.imshow(
    coverage_map,
    cmap=cmap,
    vmin=0,
    vmax=2,
    origin="lower",
    extent=plot_extent,
    interpolation="nearest"
)

ax.set_title("Preliminary Mapping Coverage")
ax.set_xlabel("World X position (m)")
ax.set_ylabel("World Y position (m)")
ax.set_aspect("equal")

legend_elements = [
    Patch(facecolor="#303030", label="Ground-truth obstacle"),
    Patch(facecolor="#B8B8B8", label="Unexplored floor"),
    Patch(facecolor="#39977C", label="Observed floor")
]

ax.legend(
    handles=legend_elements,
    loc="upper center",
    bbox_to_anchor=(0.5, -0.08),
    ncol=2
)

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "mapping_coverage_map.png",
    dpi=300,
    bbox_inches="tight"
)

plt.close()


# 12. Generate completeness percentage graph
fig, ax = plt.subplots(figsize=(8, 6))

labels = ["Observed", "Unexplored"]

values = [
    completeness,
    unexplored_percentage
]

bars = ax.bar(
    labels,
    values,
    color=["#39977C", "#B8B8B8"],
    width=0.5
)

for bar, value in zip(bars, values):

    ax.text(
        bar.get_x() + bar.get_width() / 2,
        value + 2,
        f"{value:.2f}%",
        ha="center"
    )

ax.set_ylim(0, 110)
ax.set_ylabel("Percentage of reference floor area (%)")
ax.set_title("Preliminary Mapping Completeness")
ax.grid(axis="y", alpha=0.2)

plt.tight_layout()

plt.savefig(
    RESULTS_DIR / "mapping_completeness.png",
    dpi=300
)

plt.close()


# 13. Display results
print("\nPRELIMINARY MAPPING COMPLETENESS")
print("-" * 50)

for metric, value in metrics.items():
    print(f"{metric}: {value:.2f}")

print("\nResults saved successfully.")
print(f"Output directory: {RESULTS_DIR}")
