import numpy as np


def classify_obstacles(X, Y, geometry):

    X = np.round(X, 8)
    Y = np.round(Y, 8)

    obstacles = np.zeros(X.shape, dtype=bool)

    for obj in geometry:

        x_min = round(float(obj["x_min"]), 8)
        x_max = round(float(obj["x_max"]), 8)
        y_min = round(float(obj["y_min"]), 8)
        y_max = round(float(obj["y_max"]), 8)

        obstacles |= (
            (X >= x_min)
            & (X < x_max)
            & (Y >= y_min)
            & (Y < y_max)
        )

    return obstacles
