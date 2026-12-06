import csv
from pathlib import Path
from statistics import mean, stdev
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
rows = []

def read_metrics(path):
    with open(path) as f:
        return {
            r["Metric"]: float(r["Value"])
            for r in csv.DictReader(f)
        }

for i in range(1, 7):
    mission = f"mission_{i:02d}"
    folder = root / mission

    with open(folder / "custom_robot_mapping_completeness.csv") as f:
        c = next(csv.DictReader(f))

    a = read_metrics(
        folder / "custom_robot_mapping_accuracy.csv"
    )
    o = read_metrics(
        folder / "custom_robot_occupancy_agreement.csv"
    )

    rows.append({
        "Mission": mission,
        "Coverage (%)": float(c["mapping_completeness_pct"]),
        "Observed area (m2)": float(c["observed_floor_m2"]),
        "Correctly free (%)": float(c["correctly_free_pct"]),
        "Falsely occupied (%)": float(c["falsely_occupied_pct"]),
        "Mean error (cm)": a["Mean absolute error (cm)"],
        "RMSE (cm)": a["RMSE (cm)"],
        "Within 10 cm (%)": a["Within 10 cm (%)"],
        "Occupied IoU": o["Occupied-space IoU"],
        "Free IoU": o["Free-space IoU"],
        "Accuracy (%)": o["Classification accuracy (%)"],
        "Precision (%)": o["Occupied-space precision (%)"],
        "Recall (%)": o["Occupied-space recall (%)"]
    })

with open(root / "final_mapping_results.csv", "w") as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)

with open(root / "final_mapping_summary_statistics.csv", "w") as f:
    writer = csv.writer(f)
    writer.writerow(["Metric", "N", "Mean", "Sample SD", "Min", "Max"])

    for metric in list(rows[0])[1:]:
        values = [r[metric] for r in rows[1:5]]
        writer.writerow([
            metric, len(values),
            round(mean(values), 4),
            round(stdev(values), 4),
            min(values), max(values)
        ])

fig, axes = plt.subplots(1, 2, figsize=(10, 4.5))
labels = ["M01*", "M02", "M03", "M04", "M05", "M06*"]
colors = ["gray"] + ["steelblue"] * 4 + ["gray"]

for ax, metric in zip(
    axes, ["Coverage (%)", "RMSE (cm)"]
):
    ax.bar(labels, [r[metric] for r in rows], color=colors)
    ax.set_ylabel(metric)
    ax.grid(axis="y", alpha=0.25)

axes[0].set_ylim(0, 100)
axes[0].set_title("Mapping completeness")
axes[1].set_title("Spatial mapping error")

fig.text(
    0.5, 0.01,
    "* M01: premature termination; M06: supplementary",
    ha="center", fontsize=9
)

fig.tight_layout(rect=[0, 0.05, 1, 1])
fig.savefig(root / "final_mapping_performance.png", dpi=300)
plt.close(fig)

print("Definitive mapping results saved.")
