"""Resolve RViz clicks to nearby, reachable cells in the Nav2 costmap."""

import math

import numpy as np
from scipy.ndimage import label


def costmap_cell(x, y, origin, resolution):
    return (math.floor((y - origin.y) / resolution),
            math.floor((x - origin.x) / resolution))


def nearby_goal(costs, occupancy, origin, resolution, start, clicked, radius):
    """Return reachable goal XY or None, using only observed free cells."""
    row, col = costmap_cell(*clicked, origin, resolution)
    height, width = costs.shape
    if (not 0 <= row < height or not 0 <= col < width
            or occupancy[row, col] not in (-1, 0)):
        return None

    # The default four-neighbor connectivity excludes diagonal gaps in walls.
    regions, _ = label((costs < 253) & (occupancy == 0))
    region = regions[start]
    if region == 0:
        return None
    if regions[row, col] == region:
        return clicked

    cells = math.ceil(radius / resolution)
    top, left = max(0, row - cells), max(0, col - cells)
    rows, cols = np.nonzero(regions[top:row + cells + 1, left:col + cells + 1] == region)
    if not len(rows):
        return None
    x = origin.x + (left + cols + .5) * resolution
    y = origin.y + (top + rows + .5) * resolution
    distance = np.hypot(x - clicked[0], y - clicked[1])
    closest = int(np.argmin(distance))
    if distance[closest] <= radius:
        return float(x[closest]), float(y[closest])
    return None
