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