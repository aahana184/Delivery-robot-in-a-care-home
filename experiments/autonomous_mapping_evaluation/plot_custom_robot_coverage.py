import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

# The coverage CSV holds one recorded mission only.
RUN_NAME = "fresh-mission-1"

with open(
    RESULTS_DIR / "custom_robot_coverage_over_time.csv"
) as file:
    rows = list(csv.DictReader(file))

time = [
    float(row["exploration_elapsed_s"])
    for row in rows
]

coverage = [
    float(row["mapping_completeness_pct"])
    for row in rows
]

correct_free = [
    float(row["correctly_free_pct"])
    for row in rows
]

fig, ax = plt.subplots(figsize=(9, 5))

ax.plot(
    time,
    coverage,
    color="royalblue",
    linewidth=2,
    label="Mapping completeness"
)

ax.plot(
    time,
    correct_free,
    color="seagreen",
    linestyle="--",
    linewidth=1.5,
    label="Correctly mapped free space"
)

ax.scatter(
    [time[0], time[-1]],
    [coverage[0], coverage[-1]],
    color="royalblue",
    zorder=5
)

# Put the starting value below the curve so the line does not
# run through the text.
ax.annotate(
    f"{coverage[0]:.2f}%",
    (time[0], coverage[0]),
    xytext=(10, -18),
    textcoords="offset points"
)

ax.annotate(
    f"{coverage[-1]:.2f}%",
    (time[-1], coverage[-1]),
    xytext=(-10, 12),
    textcoords="offset points",
    ha="right"
)

ax.set_xlabel("Elapsed exploration time (s)")
ax.set_ylabel("Reference floor coverage (%)")
ax.set_title(
    "Autonomous Exploration: Mapping Coverage Over Time\n"
    f"{RUN_NAME} (single mission, n = 1)"
)

ax.set_ylim(0, 105)
ax.set_xlim(left=0)
ax.grid(alpha=0.25)
ax.legend(loc="lower right")

fig.tight_layout()

output = RESULTS_DIR / "custom_robot_coverage_over_time.png"

fig.savefig(output, dpi=300)
plt.close(fig)

print("Figure saved to:", output)
