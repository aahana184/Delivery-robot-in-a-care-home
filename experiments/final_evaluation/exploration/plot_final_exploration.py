import csv
from pathlib import Path
from statistics import mean, stdev
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
rows = []

fig, ax = plt.subplots(figsize=(9, 5))

for i in range(2, 7):
    mission = f"mission_{i:02d}"
    folder = root / mission

    with open(folder / "custom_robot_coverage_over_time.csv") as f:
        coverage = list(csv.DictReader(f))

    with open(folder / "custom_robot_exploration_efficiency.csv") as f:
        efficiency = {
            r["Metric"]: float(r["Value"])
            for r in csv.DictReader(f)
        }

    times = [
        float(r["exploration_elapsed_s"])
        for r in coverage
    ]

    values = [
        float(r["mapping_completeness_pct"])
        for r in coverage
    ]

    ax.plot(
        times, values,
        label=f"Mission {i:02d}" + (
            " (supplementary)" if i == 6 else ""
        ),
        linestyle="--" if i == 6 else "-",
        linewidth=1.8
    )

    rows.append({
        "Mission": mission,
        "Duration (s)": efficiency["Exploration duration (s)"],
        "Distance (m)": efficiency["Cumulative distance travelled (m)"],
        "Mean speed (m/s)": efficiency["Mean translational speed (m/s)"],
        "Initial coverage (%)": values[0],
        "Final coverage (%)": values[-1],
        "Coverage gain (pp)": values[-1] - values[0]
    })

ax.set_xlabel("Exploration elapsed time (s)")
ax.set_ylabel("Mapping completeness (%)")
ax.set_title("Autonomous exploration coverage over time")
ax.set_ylim(0, 100)
ax.set_xlim(left=0)
ax.grid(alpha=0.25)
ax.legend()
fig.tight_layout()
fig.savefig(root / "coverage_over_time_comparison.png",
            dpi=300, bbox_inches="tight")
plt.close(fig)

with open(root / "combined_exploration_results.csv", "w") as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)

with open(root / "exploration_summary_statistics.csv", "w") as f:
    writer = csv.writer(f)
    writer.writerow(["Metric", "N", "Mean", "Sample SD", "Min", "Max"])

    for metric in list(rows[0])[1:]:
        values = [r[metric] for r in rows[:4]]
        writer.writerow([
            metric, len(values),
            round(mean(values), 4),
            round(stdev(values), 4),
            round(min(values), 4),
            round(max(values), 4)
        ])

print("Combined exploration analysis complete.")
print("Results saved to:", root)
