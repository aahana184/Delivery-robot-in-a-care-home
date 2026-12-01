from pathlib import Path
import argparse


BASE_DIR = Path(__file__).resolve().parent


def get_config():

    parser = argparse.ArgumentParser(
        description="Evaluate a SLAM mapping experiment."
    )

    parser.add_argument(
        "--map",
        default="preliminary_slam_map.yaml",
        help="SLAM map YAML filename"
    )

    parser.add_argument(
        "--output",
        default=None,
        help="Name of the experiment results folder"
    )

    parser.add_argument(
        "--offset-x",
        type=float,
        default=-3.1
    )

    parser.add_argument(
        "--offset-y",
        type=float,
        default=-4.0
    )

    args = parser.parse_args()

    map_path = BASE_DIR / "maps" / args.map

    if not map_path.is_file():
        raise FileNotFoundError(
            f"Map not found: {map_path}"
        )

    output_name = args.output or map_path.stem

    results_dir = BASE_DIR / "results" / output_name

    results_dir.mkdir(parents=True, exist_ok=True)

    return (
        map_path,
        results_dir,
        args.offset_x,
        args.offset_y
    )
    