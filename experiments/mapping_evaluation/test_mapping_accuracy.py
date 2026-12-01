import ast
from pathlib import Path
import numpy as np


# Load the actual distance function from the evaluation script
script = Path(__file__).parent / "mapping_accuracy.py"
tree = ast.parse(script.read_text())

function = next(
    node for node in tree.body
    if isinstance(node, ast.FunctionDef)
    and node.name == "distance_to_surface"
)

namespace = {"np": np}

exec(
    compile(ast.Module(body=[function], type_ignores=[]),
            str(script), "exec"),
    namespace
)

distance_to_surface = namespace["distance_to_surface"]


# Define a rectangular ground-truth wall
wall = {
    "x_min": 0.0,
    "x_max": 0.2,
    "y_min": 0.0,
    "y_max": 2.0
}


# Define test positions
tests = [
    ("Point on wall surface", 0.0, 1.0, 0.0),
    ("Point 10 cm outside wall", -0.1, 1.0, 0.1),
    ("Point 20 cm outside wall", -0.2, 1.0, 0.2),
    ("Point inside wall", 0.1, 1.0, 0.1),
    ("Point diagonally outside wall", -0.3, -0.4, 0.5)
]


# Compare calculated distances with known distances
print("\nMAPPING ACCURACY VALIDATION")
print("-" * 50)

for name, x, y, expected in tests:

    calculated = float(distance_to_surface(
        np.array([x]),
        np.array([y]),
        wall
    )[0])

    passed = np.isclose(calculated, expected)

    print(f"\n{name}")
    print(f"Expected: {expected * 100:.2f} cm")
    print(f"Calculated: {calculated * 100:.2f} cm")
    print(f"Status: {'PASS' if passed else 'FAIL'}")

    assert passed, f"Validation failed: {name}"

print("\nAll distance calculation tests passed.")