import csv
from pathlib import Path
from statistics import mean, stdev
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent.parent
output = root / "combined"

metrics = {
    "mapping_completeness_metrics.csv": {
        "Mapping completeness (%)": "Coverage (%)",
        "Observed floor area (m2)": "Observed area (m2)"
    },
    "mapping_accuracy_metrics.csv": {
        "Mean error (cm)": "Mean error (cm)",
        "RMSE (cm)": "Mapping RMSE (cm)",
        "Maximum error (cm)": "Maximum error (cm)",
        "Within 10 cm (%)": "Within 10 cm (%)"
    },
    "occupancy_agreement_metrics.csv": {
        "Occupied-space IoU": "Occupied IoU",
        "Free-space IoU": "Free IoU",
        "Classification accuracy (%)": "Accuracy (%)",
        "Occupied-space precision (%)": "Precision (%)",
        "Occupied-space recall (%)": "Recall (%)"
    },
    "dimension_accuracy_metrics.csv": {
        "Mean SLAM width (m)": "SLAM corridor width (m)",
        "Mean absolute error (cm)": "Corridor MAE (cm)",
        "Measurement availability (%)": "Measurement availability (%)"
    }
}

rows = []

for i in range(1, 7):
    mission = f"mission_{i:02d}"
    stage = "termination" if i == 1 else "exploration-end"
    cohort = (
        "Early termination" if i == 1 else
        "Supplementary" if i == 6 else
        "Primary exploration-end"
    )

    row = {
        "Mission": mission,
        "Stage": stage,
        "Cohort": cohort
    }

    for filename, selected in metrics.items():
        with open(root / mission / stage / filename) as f:
            values = {
                r["Metric"]: float(r["Value"])
                for r in csv.DictReader(f)
            }

        for original, renamed in selected.items():
            row[renamed] = values[original]

    rows.append(row)

with open(output / "combined_mapping_results.csv", "w") as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)

primary = rows[1:5]

with open(output / "mapping_summary_statistics.csv", "w") as f:
    writer = csv.writer(f)
    writer.writerow(["Metric", "N", "Mean", "Sample SD", "Min", "Max"])

    for metric in list(rows[0])[3:]:
        values = [r[metric] for r in primary]
        writer.writerow([
            metric, len(values),
            round(mean(values), 4),
            round(stdev(values), 4),
            min(values), max(values)
        ])

labels = [f"M{i:02d}" for i in range(1, 7)]
colors = ["gray"] + ["steelblue"] * 4 + ["gray"]

fig, axes = plt.subplots(1, 2, figsize=(10, 4))

for ax, metric, title in [
    (axes[0], "Coverage (%)", "Mapping completeness"),
    (axes[1], "Mapping RMSE (cm)", "Mapping reconstruction error")
]:
    values = [r[metric] for r in rows]
    bars = ax.bar(labels, values, color=colors)
    ax.bar_label(bars, fmt="%.2f", fontsize=8)
    ax.set_title(title)
    ax.set_ylabel(metric)
    ax.set_ylim(0, max(values) * 1.18)
    ax.grid(axis="y", alpha=0.2)

fig.text(
    0.5, 0.02,
    "M01: early termination; M06: supplementary",
    ha="center", fontsize=9
)
fig.tight_layout(rect=[0, 0.06, 1, 1])
fig.savefig(output / "mapping_performance_comparison.png",
            dpi=300, bbox_inches="tight")
plt.close(fig)

fig, ax = plt.subplots(figsize=(8, 4))
x = list(range(6))

ax.bar([v - 0.18 for v in x],
       [r["Occupied IoU"] for r in rows],
       width=0.36, label="Occupied space")

ax.bar([v + 0.18 for v in x],
       [r["Free IoU"] for r in rows],
       width=0.36, label="Free space")

ax.set_xticks(x, labels)
ax.set_ylim(0, 1.1)
ax.set_ylabel("Intersection over Union")
ax.set_title("Occupancy agreement across missions")
ax.legend()
ax.grid(axis="y", alpha=0.2)

fig.text(
    0.5, 0.02,
    "M01: early termination; M06: supplementary",
    ha="center", fontsize=9
)
fig.tight_layout(rect=[0, 0.06, 1, 1])
fig.savefig(output / "occupancy_agreement_comparison.png",
            dpi=300, bbox_inches="tight")
plt.close(fig)

print("Combined mapping evaluation complete.")
print("Primary statistical cohort: missions 02-05 (n=4)")
print("Results saved to:", output)

for file in sorted(output.iterdir()):
    print(file.name)
