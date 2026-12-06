import sys
import json
from pathlib import Path

frozen = Path(sys.argv[1])
bundle = Path(sys.argv[2])
results = Path(sys.argv[3])

sys.path.insert(
    0, str(frozen / "experiments/autonomous_mapping_evaluation")
)

import custom_robot_exploration_efficiency as efficiency
import custom_robot_coverage_over_time as coverage

for i in range(2, 7):
    mission = f"mission_{i:02d}"
    run = bundle / mission
    output = results / "exploration" / mission
    output.mkdir(parents=True, exist_ok=True)

    audit = json.loads(
        (run / "offline-mission-audit.json").read_text()
    )

    start = float(audit["exploration_start_sim_absolute_s"])
    duration = float(audit["exploration_duration_sim_s"])
    end = start + duration

    print(f"\n===== {mission} =====", flush=True)

    original = efficiency.path_metrics

    def corrected_metrics(times, positions, start_time, end_time):
        return original(times, positions, start, end)

    efficiency.RUN_DIR = run
    efficiency.RESULTS_DIR = output
    efficiency.path_metrics = corrected_metrics

    try:
        efficiency.main()
    finally:
        efficiency.path_metrics = original

    coverage.RUN_DIR = run
    coverage.RESULTS_DIR = output
    coverage.main()

print("\nExploration evaluation complete.")
