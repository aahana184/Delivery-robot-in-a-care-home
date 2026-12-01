import csv
from pathlib import Path

import numpy as np

from load_maps import load_map, find_runs


BASE_DIR = Path(__file__).resolve().parent

GROUND_TRUTH_FILE = (
    BASE_DIR.parent
    / "mapping_evaluation"
    / "data"
    / "ground_truth_geometry.csv"
)

RESULTS_DIR = BASE_DIR / "results"
RESULTS_DIR.mkdir(exist_ok=True)

REFERENCE_RESOLUTION = 0.05


def create_reference_grid():

    with open(GROUND_TRUTH_FILE) as file:
        geometry = list(csv.DictReader(file))

    x = -4.95 + (np.arange(198) + 0.5) * REFERENCE_RESOLUTION
    y = -6.0 + (np.arange(240) + 0.5) * REFERENCE_RESOLUTION

    X, Y = np.meshgrid(x, y)

    obstacles = np.zeros(X.shape, dtype=bool)

    for obj in geometry:

        obstacles |= (
            (X >= float(obj["x_min"]))
            & (X <= float(obj["x_max"]))
            & (Y >= float(obj["y_min"]))
            & (Y <= float(obj["y_max"]))
        )

    return X, Y, ~obstacles


def inverse_transform(X, Y, tx, ty, yaw):

    dx = X - tx
    dy = Y - ty

    local_x = np.cos(yaw) * dx + np.sin(yaw) * dy
    local_y = -np.sin(yaw) * dx + np.cos(yaw) * dy

    return local_x, local_y


def project_map(result, X, Y):

    tx, ty, yaw = result["world_from_map"]

    map_x, map_y = inverse_transform(
        X, Y, tx, ty, yaw
    )

    origin = result["origin"]
    position = origin["position"]
    q = origin["orientation"]

    quaternion = np.array(
        [q["x"], q["y"], q["z"], q["w"]]
    )

    if not np.isfinite(quaternion).all():
        raise ValueError("Invalid map origin quaternion")

    if not np.isclose(np.linalg.norm(quaternion), 1.0):
        raise ValueError("Non-unit map origin quaternion")

    if abs(q["x"]) > 1e-6 or abs(q["y"]) > 1e-6:
        raise ValueError("Non-planar map origin")

    origin_yaw = 2 * np.arctan2(q["z"], q["w"])

    grid_x, grid_y = inverse_transform(
        map_x,
        map_y,
        position["x"],
        position["y"],
        origin_yaw
    )

    resolution = result["resolution"]

    cols = np.floor(grid_x / resolution).astype(int)
    rows = np.floor(grid_y / resolution).astype(int)

    inside = (
        (cols >= 0)
        & (cols < result["width"])
        & (rows >= 0)
        & (rows < result["height"])
    )

    projected = np.full(X.shape, -1, dtype=int)

    projected[inside] = result["grid"][
        rows[inside], cols[inside]
    ]

    return projected


def evaluate_coverage(result, X, Y, reference_free):

    projected = project_map(result, X, Y)

    observed = reference_free & (projected != -1)
    unexplored = reference_free & (projected == -1)
    correctly_free = reference_free & (projected == 0)
    falsely_occupied = reference_free & (projected == 100)

    cell_area = REFERENCE_RESOLUTION ** 2

    total = np.sum(reference_free)
    observed_count = np.sum(observed)

    if total == 0:
        raise ValueError("No reference floor cells")

    return {
        "recording": result["run"],
        "reference_floor_m2": total * cell_area,
        "observed_floor_m2": observed_count * cell_area,
        "unexplored_floor_m2": np.sum(unexplored) * cell_area,
        "mapping_completeness_pct": observed_count / total * 100,
        "correctly_free_pct": np.sum(correctly_free) / total * 100,
        "falsely_occupied_pct": np.sum(falsely_occupied) / total * 100
    }


def main():

    X, Y, reference_free = create_reference_grid()

    results = []

    for run_dir in find_runs():

        if run_dir.name.startswith("stability-exploration-fixes"):
            print("\nExcluded failed startup run:", run_dir.name)
            continue

        result = load_map(run_dir)

        metrics = evaluate_coverage(
            result, X, Y, reference_free
        )

        results.append(metrics)

        print("\n" + result["run"])
        print("-" * 50)

        for name, value in metrics.items():
            if name != "recording":
                print(f"{name}: {value:.2f}")

    if not results:
        raise ValueError("No eligible recordings")

    output = RESULTS_DIR / "mapping_completeness.csv"

    with open(output, "w", newline="") as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(results[0].keys()),
            lineterminator="\n"
        )

        writer.writeheader()

        for result in results:
            writer.writerow({
                key: round(float(value), 4)
                if key != "recording" else value
                for key, value in result.items()
            })

    print("\nResults saved to:", output)


if __name__ == "__main__":
    main()
