import numpy as np
from grid_utils import coordinate_to_index


# Test 1: Basic coordinate conversion
indices = coordinate_to_index(
    [-0.01, 0.0, 0.025, 0.05, 0.075, 0.099],
    0.0,
    0.05
)

np.testing.assert_array_equal(
    indices,
    [-1, 0, 0, 1, 1, 1]
)

print("PASS: Basic coordinate conversion")


# Test 2: Reference grid indexing
resolution = 0.05

slam_x_min = -1.875 - 3.1
slam_y_min = -2.050 - 4.0

for axis, reference_min, slam_min, count in [
    ("X", -4.95, slam_x_min, 198),
    ("Y", -6.0, slam_y_min, 240)
]:
    coordinates = (
        reference_min
        + (np.arange(count) + 0.5) * resolution
    )

    indices = coordinate_to_index(
        coordinates,
        slam_min,
        resolution
    )

    differences = np.diff(indices)

    assert len(np.unique(indices)) == count
    assert np.all(differences == 1)

    print(f"PASS: {axis}-axis has no skipped or duplicated cells")


print("All grid indexing tests passed.")