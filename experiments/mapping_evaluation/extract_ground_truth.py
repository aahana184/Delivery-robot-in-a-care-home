
"""
Extract ground-truth geometry from the Gazebo care-home model.

The extracted geometry is used for offline evaluation of SLAM
mapping accuracy, not for robot navigation.
"""

import xml.etree.ElementTree as ET
import csv
from pathlib import Path


# Define file paths
PROJECT_ROOT = Path(__file__).resolve().parents[2]

SDF_PATH = (
    PROJECT_ROOT
    / "ros2_ws/src/carehome_simulation/models/care_home/model.sdf"
)

OUTPUT_DIR = Path(__file__).resolve().parent / "data"
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

OUTPUT_FILE = OUTPUT_DIR / "ground_truth_geometry.csv"


def extract_geometry(sdf_path):
    """Extract physical objects from the care-home SDF model."""

    tree = ET.parse(sdf_path)
    root = tree.getroot()

    objects = []

    for link in root.findall(".//model/link"):

        name = link.attrib["name"]

        # Exclude the floor
        if name == "floor":
            continue

        # Extract collision geometry rather than visual geometry
        size_element = link.find("collision/geometry/box/size")

        # Exclude visual-only objects
        if size_element is None:
            continue

        # Extract position and orientation
        pose = list(map(float, link.findtext("pose").split()))
        x, y, z, roll, pitch, yaw = pose

        # Extract physical dimensions
        size_x, size_y, size_z = map(
            float, size_element.text.split()
        )

        # This implementation assumes axis-aligned boxes
        if any(abs(angle) > 1e-9 for angle in (roll, pitch, yaw)):
            raise ValueError(f"Rotated object not supported: {name}")

        # Classify the object
        if "wall" in name or "partition" in name:
            category = "wall"
        elif "bed" in name:
            category = "bed"
        elif "counter" in name:
            category = "counter"
        else:
            category = "other"

        # Calculate object boundaries
        objects.append({
            "name": name,
            "category": category,
            "x": x,
            "y": y,
            "z": z,
            "size_x": size_x,
            "size_y": size_y,
            "size_z": size_z,
            "x_min": x - size_x / 2,
            "x_max": x + size_x / 2,
            "y_min": y - size_y / 2,
            "y_max": y + size_y / 2
        })

    return objects


def save_geometry(objects):
    """Save extracted geometry to a CSV file."""

    if not objects:
        raise ValueError("No physical objects were extracted.")

    with OUTPUT_FILE.open("w", newline="") as file:
        writer = csv.DictWriter(
            file,
            fieldnames=objects[0].keys()
        )

        writer.writeheader()
        writer.writerows(objects)


def main():

    objects = extract_geometry(SDF_PATH)

    save_geometry(objects)

    print("Ground-truth extraction complete.")
    print(f"Total objects: {len(objects)}")

    for category in ["wall", "bed", "counter", "other"]:
        count = sum(
            obj["category"] == category for obj in objects
        )
        print(f"{category.capitalize()}: {count}")

    print(f"Results saved to: {OUTPUT_FILE}")


if __name__ == "__main__":
    main()
