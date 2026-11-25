
"""
Visualise the ground-truth geometry of the care-home environment.

This figure provides a reference for evaluating the accuracy
of the SLAM-generated occupancy map.
"""

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Patch


# Define file paths
BASE_DIR = Path(__file__).resolve().parent

CSV_PATH = BASE_DIR / "data" / "ground_truth_geometry.csv"

RESULTS_DIR = BASE_DIR / "results"
RESULTS_DIR.mkdir(parents=True, exist_ok=True)

OUTPUT_PATH = RESULTS_DIR / "ground_truth_map.png"


# Load extracted geometry
with CSV_PATH.open("r") as file:
    objects = list(csv.DictReader(file))


# Define colours for each object category
colours = {
    "wall": "#333333",
    "bed": "#81A99A",
    "counter": "#C49A62",
    "other": "#999999"
}


# Create figure
fig, ax = plt.subplots(figsize=(8, 10))


# Draw each physical object
for obj in objects:

    x_min = float(obj["x_min"])
    y_min = float(obj["y_min"])

    width = float(obj["size_x"])
    height = float(obj["size_y"])

    category = obj["category"]

    rectangle = Rectangle(
        (x_min, y_min),
        width,
        height,
        facecolor=colours[category],
        edgecolor="black",
        linewidth=0.5
    )

    ax.add_patch(rectangle)


# Label rooms
ax.text(-3.1, -4, "Nurse station", ha="center")
ax.text(-3.1, 4, "Kitchen", ha="center")

ax.text(2.6, -4, "Room 1", ha="center")
ax.text(2.6, 0, "Room 2", ha="center")
ax.text(2.6, 4, "Room 3", ha="center")

ax.text(
    0, 0, "Corridor",
    ha="center",
    va="center",
    rotation=90
)


# Create legend
legend_elements = [
    Patch(facecolor=colours["wall"], label="Walls"),
    Patch(facecolor=colours["bed"], label="Beds"),
    Patch(facecolor=colours["counter"], label="Counters")
]

ax.legend(
    handles=legend_elements,
    loc="upper center",
    bbox_to_anchor=(0.5, -0.08),
    ncol=3
)


# Configure graph
ax.set_title("Ground-Truth Care-Home Environment")
ax.set_xlabel("X position (m)")
ax.set_ylabel("Y position (m)")

ax.set_xlim(-5.5, 5.5)
ax.set_ylim(-6.5, 6.5)

ax.set_aspect("equal")
ax.set_axisbelow(True)
ax.grid(True, linestyle="--", alpha=0.3)


# Save figure
fig.tight_layout()

fig.savefig(
    OUTPUT_PATH,
    dpi=300,
    bbox_inches="tight"
)

plt.close(fig)

print("Ground-truth visualisation complete.")
print(f"Figure saved to: {OUTPUT_PATH}")
