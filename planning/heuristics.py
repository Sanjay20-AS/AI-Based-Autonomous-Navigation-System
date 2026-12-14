"""Admissible heuristic functions for grid-based A* path planning."""

import math
from collections.abc import Callable

GridCell = tuple[int, int]
SQRT2: float = math.sqrt(2.0)


def manhattan_distance(a: GridCell, b: GridCell) -> float:
    """Return Manhattan distance between two (row, col) cells for 4-dir movement."""
    return float(abs(a[0] - b[0]) + abs(a[1] - b[1]))


def octile_distance(a: GridCell, b: GridCell) -> float:
    """Return Octile distance between two (row, col) cells for 8-dir movement."""
    dr = abs(a[0] - b[0])
    dc = abs(a[1] - b[1])
    return min(dr, dc) * SQRT2 + abs(dr - dc)


def get_heuristic(
    allow_diagonal: bool,
) -> Callable[[GridCell, GridCell], float]:
    """Return the admissible heuristic function for the requested movement mode."""
    return octile_distance if allow_diagonal else manhattan_distance
