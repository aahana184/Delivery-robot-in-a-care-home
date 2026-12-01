
from pathlib import Path
from evaluation_config import get_config
import csv
import yaml
import numpy as np
import matplotlib.pyplot as plt

from PIL import Image
from matplotlib.patches import Rectangle, Patch
from matplotlib.colors import ListedColormap, BoundaryNorm


# 1. Define file paths
BASE_DIR = Path(__file__).resolve().parent

GROUND_TRUTH_FILE = BASE_DIR / "data" / "ground_truth_geometry.csv"
SLAM_YAML, RESULTS_DIR, offset_x, offset_y = get_config()




OUTPUT_FILE = RESULTS_DIR / "map_overlay.png"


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
    raise ValueError("Additional map transformation required.")


# 4. Load SLAM occupancy image
image_path = SLAM_YAML.parent / metadata["image"]
map_data = np.array(Image.open(image_path).convert("L"))

height, width = map_data.shape

if not np.isin(map_data, [0, 205, 254]).all():
    raise ValueError("Unexpected occupancy pixel values.")


# 5. Classify occupancy cells
# 0 = occupied
# 1 = free
# 2 = unknown

classified_map = np.full(map_data.shape, 2)

classified_map[map_data == 0] = 0
classified_map[map_data == 254] = 1


# 6. Initial coordinate alignment
# Based on the robot's known Gazebo starting position.
# This is a provisional alignment for visual inspection.




x_min = origin_x + offset_x
x_max = x_min + width * resolution

y_min = origin_y + offset_y
y_max = y_min + height * resolution


# 7. Create comparison figure
fig, ax = plt.subplots(figsize=(10, 12))

cmap = ListedColormap([
    "#303030",  # Occupied
    "#FFFFFF",  # Free
    "#C0C0C0"   # Unknown
])

norm = BoundaryNorm(
    [-0.5, 0.5, 1.5, 2.5],
    cmap.N
)

ax.imshow(
    classified_map,
    cmap=cmap,
    norm=norm,
    origin="upper",
    extent=[x_min, x_max, y_min, y_max],
    interpolation="nearest",
    alpha=0.85,
    zorder=1
)


# 8. Overlay ground-truth geometry
for obj in geometry:

    x = float(obj["x_min"])
    y = float(obj["y_min"])

    size_x = float(obj["size_x"])
    size_y = float(obj["size_y"])

    category = obj["category"]

    if category == "wall":
        colour = "#D62728"

    elif category == "bed":
        colour = "#2CA02C"

    elif category == "counter":
        colour = "#FF7F0E"

    else:
        colour = "#9467BD"

    rectangle = Rectangle(
        (x, y),
        size_x,
        size_y,
        facecolor="none",
        edgecolor=colour,
        linewidth=1.5,
        zorder=2
    )

    ax.add_patch(rectangle)


# 9. Configure figure
ax.set_title(
    "Ground Truth and Preliminary SLAM Map Overlay"
)

ax.set_xlabel("World X position (m)")
ax.set_ylabel("World Y position (m)")

ax.set_xlim(-5.5, 5.5)
ax.set_ylim(-6.5, 6.5)

ax.set_aspect("equal")
ax.grid(alpha=0.15)


# 10. Add legend
legend_elements = [
    Patch(facecolor="#303030", label="SLAM occupied"),
    Patch(facecolor="white", edgecolor="black",
          label="SLAM free"),
    Patch(facecolor="#C0C0C0", label="SLAM unknown"),
    Patch(facecolor="none", edgecolor="#D62728",
          label="Ground-truth walls"),
    Patch(facecolor="none", edgecolor="#2CA02C",
          label="Ground-truth beds"),
    Patch(facecolor="none", edgecolor="#FF7F0E",
          label="Ground-truth counters")
]

ax.legend(
    handles=legend_elements,
    loc="upper center",
    bbox_to_anchor=(0.5, -0.08),
    ncol=2
)


# 11. Save figure
plt.tight_layout()
plt.savefig(OUTPUT_FILE, dpi=300, bbox_inches="tight")
plt.close()


# 12. Print results
print("Map overlay generated successfully.")
print(f"Ground-truth objects: {len(geometry)}")
print(f"SLAM map dimensions: {width} x {height}")
print(f"Map resolution: {resolution} m/pixel")
print(f"Initial X offset: {offset_x} m")
print(f"Initial Y offset: {offset_y} m")
print(f"Figure saved to: {OUTPUT_FILE}")
