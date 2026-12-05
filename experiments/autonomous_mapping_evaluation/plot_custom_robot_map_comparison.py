import csv
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Patch

from load_maps import load_map
from ground_truth_grid import classify_obstacles

from mapping_completeness import (
    project_map,
    GROUND_TRUTH_FILE,
    REFERENCE_RESOLUTION
)

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

RUN_DIR = (
    BASE_DIR.parent
    / "outputs"
    / "custom_robot_evaluation"
    / "fresh-mission-1"
)

result = load_map(
    RUN_DIR,
    map_filename="extracted_exploration_map.json",
    alignment_filename="offline-alignment.json"
)

# Create a shared reference grid

x = -5.1 + (np.arange(204) + 0.5) * REFERENCE_RESOLUTION
y = -6.15 + (np.arange(246) + 0.5) * REFERENCE_RESOLUTION

X, Y = np.meshgrid(x, y)

with open(GROUND_TRUTH_FILE) as file:
    geometry = list(csv.DictReader(file))

ground_truth = np.zeros(X.shape, dtype=int)

occupied = classify_obstacles(X, Y, geometry)

ground_truth[occupied] = 100

# Project SLAM map into Gazebo coordinates

slam = project_map(result, X, Y)

# Shared occupancy colour scheme

cmap = ListedColormap([
    "#BDBDBD",
    "#FFFFFF",
    "#222222"
])

norm = BoundaryNorm(
    [-1.5, -0.5, 0.5, 100.5],
    cmap.N
)

extent = [-5.1, 5.1, -6.15, 6.15]

fig, axes = plt.subplots(
    1, 2,
    figsize=(11, 7),
    sharex=True,
    sharey=True
)

maps = [
    ground_truth,
    slam
]

titles = [
    "(a) Gazebo ground truth",
    "(b) Autonomous SLAM reconstruction"
]

for ax, grid, title in zip(axes, maps, titles):

    ax.imshow(
        grid,
        origin="lower",
        extent=extent,
        cmap=cmap,
        norm=norm,
        interpolation="nearest"
    )

    ax.set_title(title, fontsize=12)
    ax.set_xlabel("World X position (m)")
    ax.set_aspect("equal")

axes[0].set_ylabel("World Y position (m)")

legend = [
    Patch(facecolor="#222222", label="Occupied"),
    Patch(
        facecolor="#FFFFFF",
        edgecolor="black",
        label="Free"
    ),
    Patch(facecolor="#BDBDBD", label="Unknown")
]

fig.legend(
    handles=legend,
    loc="lower center",
    ncol=3,
    frameon=False
)

fig.suptitle(
    "Custom Delivery Robot: Ground Truth vs Autonomous SLAM Map\n"
    f"{RUN_DIR.name} (single mission, n = 1)",
    fontsize=14
)

fig.tight_layout(rect=[0, 0.07, 1, 0.92])

RESULTS_DIR.mkdir(exist_ok=True)

output = (
    RESULTS_DIR
    / "custom_robot_map_comparison.png"
)

fig.savefig(output, dpi=300)
plt.close(fig)

print("Figure saved to:", output)
