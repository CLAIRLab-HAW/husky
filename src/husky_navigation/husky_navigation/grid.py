"""Operations on occupancy grids that the navigation modules share.  ROS-free (numpy)."""

from __future__ import annotations

import numpy as np


def dilate(occupied: np.ndarray, radius_cells: int) -> np.ndarray:
    """The set cells of ``occupied``, grown by a disc: what lies within ``radius_cells`` of one.

    :param occupied: ``(height, width)`` bool.
    :param radius_cells: the disc's radius in cells.
    :returns: the grown grid, same shape.
    """
    grown = np.zeros_like(occupied)
    padded = np.pad(occupied, radius_cells)
    h, w = occupied.shape
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy <= radius_cells * radius_cells:
                grown |= padded[radius_cells + dy : radius_cells + dy + h, radius_cells + dx : radius_cells + dx + w]
    return grown
