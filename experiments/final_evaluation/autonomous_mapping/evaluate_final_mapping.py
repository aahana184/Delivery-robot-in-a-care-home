import sys
from pathlib import Path

frozen = Path(sys.argv[1])
bundle = Path(sys.argv[2])
results = Path(sys.argv[3])

sys.path.insert(
    0, str(frozen / "experiments/autonomous_mapping_evaluation")
)

import custom_robot_mapping_completeness as completeness
import custom_robot_mapping_accuracy as accuracy
import custom_robot_occupancy_agreement as agreement
from load_maps import load_map

modules = [completeness, accuracy, agreement]

sys.argv = [sys.argv[0], "--robot", "carehome_delivery_robot"]

for i in range(1, 7):
    mission = f"mission_{i:02d}"
    stage = "termination" if i == 1 else "exploration-end"

    run = bundle / mission
    output = results / "autonomous_mapping" / mission
    output.mkdir(parents=True, exist_ok=True)

    print(f"\n===== {mission}: {stage} =====", flush=True)

    def verified_loader(run_dir, **kwargs):
        return load_map(
            run_dir,
            map_filename=f"{stage}-map-verified.json",
            alignment_filename="offline-alignment.json"
        )

    for module in modules:
        module.RUN_DIR = run
        module.RESULTS_DIR = output
        module.load_map = verified_loader
        module.main()

print("\nFinal autonomous mapping evaluation complete.")
