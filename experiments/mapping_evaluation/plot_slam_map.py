
from pathlib import Path
from evaluation_config import get_config

import yaml
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Patch
from PIL import Image


# Define file paths
BASE_DIR = Path(__file__).resolve().parent

MAP_YAML, RESULTS_DIR, offset_x, offset_y = get_config()




OUTPUT_FILE = RESULTS_DIR / "slam_map.png"


# Load map metadata
with open(MAP_YAML, "r") as file:
    metadata = yaml.safe_load(file)

resolution = metadata["resolution"]
origin_x, origin_y, origin_yaw = metadata["origin"]

image_path = MAP_YAML.parent / metadata["image"]

# Check assumptions for this map
if metadata["mode"] != "trinary":
    raise ValueError("Expected a trinary occupancy map.")

if metadata["negate"] != 0 or abs(origin_yaw) > 1e-9:
    raise ValueError("Map requires additional coordinate handling.")


# Load the occupancy map
image = Image.open(image_path).convert("L")
map_data = np.array(image)

height, width = map_data.shape


# Classify the saved trinary pixel values
# 0 = occupied, 254 = free, 205 = unknown
classified_map = np.full(map_data.shape, 2)

classified_map[map_data == 0] = 0
classified_map[map_data == 254] = 1

if not np.isin(map_data, [0, 205, 254]).all():
    raise ValueError("Unexpected occupancy pixel values.")


# Calculate physical map boundaries
x_min = origin_x
x_max = origin_x + width * resolution

y_min = origin_y
y_max = origin_y + height * resolution


# Define map colours
cmap = ListedColormap([
    "#303030",  # Occupied
    "#FFFFFF",  # Free
    "#A0A0A0"   # Unknown
])

norm = BoundaryNorm([-0.5, 0.5, 1.5, 2.5], cmap.N)


# Generate the figure
fig, ax = plt.subplots(figsize=(8, 10))

ax.imshow(
    classified_map,
    cmap=cmap,
    norm=norm,
    origin="upper",
    extent=[x_min, x_max, y_min, y_max],
    interpolation="nearest"
)

ax.set_title("Preliminary SLAM Map of Care-Home Environment")
ax.set_xlabel("X position in SLAM frame (m)")
ax.set_ylabel("Y position in SLAM frame (m)")
ax.set_aspect("equal")

ax.grid(alpha=0.15)


# Add legend
legend_elements = [
    Patch(facecolor="#303030", label="Occupied"),
    Patch(facecolor="#FFFFFF", edgecolor="black", label="Free"),
    Patch(facecolor="#A0A0A0", label="Unknown")
]

ax.legend(
    handles=legend_elements,
    loc="upper center",
    bbox_to_anchor=(0.5, -0.08),
    ncol=3
)

plt.tight_layout()

plt.savefig(OUTPUT_FILE, dpi=300, bbox_inches="tight")
plt.close()


# Print map information
print("SLAM map visualisation complete.")
print(f"Map width: {width} pixels")
print(f"Map height: {height} pixels")
print(f"Resolution: {resolution} m/pixel")
print(f"Physical width: {width * resolution:.2f} m")
print(f"Physical height: {height * resolution:.2f} m")
print(f"Figure saved to: {OUTPUT_FILE}")
