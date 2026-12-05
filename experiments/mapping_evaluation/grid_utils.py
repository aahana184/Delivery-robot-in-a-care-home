import numpy as np


def coordinate_to_index(coordinate, origin, resolution):
    """
    Convert physical coordinates into grid cell indices
    while correcting floating-point errors at cell boundaries.
    """

    if resolution <= 0:
        raise ValueError("Resolution must be positive.")

    scaled = (np.asarray(coordinate, dtype=float) - origin) / resolution

    nearest_integer = np.rint(scaled)

    corrected = np.where(
        np.isclose(
            scaled,
            nearest_integer,
            atol=1e-9,
            rtol=0.0
        ),
        nearest_integer,
        scaled
    )

    return np.floor(corrected).astype(int)


def aligned_cells(lower, upper, slam_min, resolution):
    """
    Find the SLAM cells whose centres lie in [lower, upper).

    `slam_min` is the world coordinate of the outer edge of SLAM
    cell 0 along this axis. The SLAM grid is extended in both
    directions, so indices can be negative or beyond the map; the
    caller treats those cells as unknown.

    Returns (indices, centres). Using the SLAM map's own cells means
    every map cell is scored exactly once, at its own centre, instead
    of being sampled from a second grid that may sit half a cell off.
    """

    if resolution <= 0:
        raise ValueError("Resolution must be positive.")

    if upper <= lower:
        raise ValueError("Upper bound must exceed lower bound.")

    first = int(np.floor((lower - slam_min) / resolution)) - 1
    last = int(np.ceil((upper - slam_min) / resolution)) + 1

    indices = np.arange(first, last + 1)

    # Round away floating-point noise so a centre that sits exactly
    # on a bound is treated the same way every time.
    centres = np.round(
        slam_min + (indices + 0.5) * resolution, 8
    )

    keep = (
        (centres >= round(lower, 8))
        & (centres < round(upper, 8))
    )

    return indices[keep], centres[keep]


def corridor_width_between_centres(
    x_coordinates,
    occupied,
    free,
    actual_left,
    actual_right,
    search_tolerance
):
    """
    Measure the corridor width along one map row.

    `x_coordinates` are the world X positions of the cell centres in
    the row, `occupied` and `free` are boolean arrays for the same
    cells, and `actual_left` / `actual_right` are the true positions
    of the two wall faces.

    The width is measured between the centres of the innermost
    occupied cell on each side. A lidar hit only tells us the wall
    face is somewhere inside that cell, so the cell centre is the
    unbiased estimate. Measuring to the corridor-side edge of the
    cells instead (the earlier method) makes every corridor look one
    cell (5 cm) too narrow.

    Returns the width in metres, or None when it cannot be measured.
    """

    x_coordinates = np.asarray(x_coordinates, dtype=float)
    occupied = np.asarray(occupied, dtype=bool)
    free = np.asarray(free, dtype=bool)

    left_candidates = x_coordinates[
        occupied
        & (np.abs(x_coordinates - actual_left)
           <= search_tolerance)
    ]

    right_candidates = x_coordinates[
        occupied
        & (np.abs(x_coordinates - actual_right)
           <= search_tolerance)
    ]

    # Both walls must have been detected
    if len(left_candidates) == 0 or len(right_candidates) == 0:
        return None

    measured_left = np.max(left_candidates)
    measured_right = np.min(right_candidates)

    measured_width = measured_right - measured_left

    if measured_width <= 0:
        return None

    # Require a continuous free-space cross-section
    interior = (
        (x_coordinates > measured_left)
        & (x_coordinates < measured_right)
    )

    if not np.any(interior):
        return None

    if not np.all(free[interior]):
        return None

    return float(measured_width)
