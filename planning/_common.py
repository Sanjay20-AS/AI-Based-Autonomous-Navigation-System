"""Shared types, validation, neighbor generation, and path reconstruction."""

from collections.abc import Iterator
from dataclasses import dataclass

import numpy as np

from mapping.occupancy_grid import FREE, OccupancyGrid
from planning.heuristics import SQRT2, GridCell

_CARDINAL_MOVES: tuple[tuple[int, int, float], ...] = (
    (-1, 0, 1.0),  # Up
    (1, 0, 1.0),   # Down
    (0, -1, 1.0),  # Left
    (0, 1, 1.0),   # Right
)

_DIAGONAL_MOVES: tuple[tuple[int, int, float], ...] = (
    (-1, -1, SQRT2),  # Up-Left
    (-1, 1, SQRT2),   # Up-Right
    (1, -1, SQRT2),   # Down-Left
    (1, 1, SQRT2),    # Down-Right
)


@dataclass(frozen=True)
class PathPlanningResult:
    """Result returned by path-planning algorithms.

    Attributes:
        found: True if a valid path from start to goal was found.
        path: Ordered list of (row, col) cells from start to goal (empty if not found).
        cost: Total accumulated movement cost along the path (0.0 if not found).
        expanded_nodes: Number of nodes popped and expanded during search.
        duration_seconds: Wall-clock planning time measured with a monotonic timer.
        algorithm: Name of the algorithm used ("astar" or "dijkstra").
        movement_mode: Movement mode used ("4dir" or "8dir").
    """

    found: bool
    path: list[GridCell]
    cost: float
    expanded_nodes: int
    duration_seconds: float
    algorithm: str
    movement_mode: str


def validate_grid_and_endpoints(
    occupancy_grid: OccupancyGrid,
    start: GridCell,
    goal: GridCell,
) -> np.ndarray:
    """Validate occupancy grid, start, and goal cells, returning the grid array.

    Raises:
        TypeError: If occupancy_grid is not an OccupancyGrid instance.
        ValueError: If start or goal is out of bounds or occupied.
    """
    if not isinstance(occupancy_grid, OccupancyGrid):
        raise TypeError("occupancy_grid must be an OccupancyGrid instance.")

    for label, cell in (("start", start), ("goal", goal)):
        row, col = cell
        if not occupancy_grid.is_within_bounds(row, col):
            raise ValueError(
                f"{label} cell {cell} is out of bounds "
                f"[0, {occupancy_grid.rows}) x [0, {occupancy_grid.cols})."
            )
        if occupancy_grid.is_occupied(row, col):
            raise ValueError(f"{label} cell {cell} is occupied.")

    return occupancy_grid.get_grid()


def iter_neighbors(
    grid: np.ndarray,
    cell: GridCell,
    allow_diagonal: bool,
) -> Iterator[tuple[GridCell, float]]:
    """Yield valid (neighbor_cell, step_cost) pairs in deterministic order.

    In 8-directional mode, diagonal moves are permitted only when both
    horizontally and vertically adjacent cells are free (no corner cutting).
    """
    rows, cols = grid.shape
    row, col = cell

    for dr, dc, cost in _CARDINAL_MOVES:
        nr, nc = row + dr, col + dc
        if 0 <= nr < rows and 0 <= nc < cols and grid[nr, nc] == FREE:
            yield (nr, nc), cost

    if allow_diagonal:
        for dr, dc, cost in _DIAGONAL_MOVES:
            nr, nc = row + dr, col + dc
            if (
                0 <= nr < rows
                and 0 <= nc < cols
                and grid[nr, nc] == FREE
                and grid[row + dr, col] == FREE
                and grid[row, col + dc] == FREE
            ):
                yield (nr, nc), cost


def reconstruct_path(
    came_from: dict[GridCell, GridCell],
    start: GridCell,
    goal: GridCell,
) -> list[GridCell]:
    """Reconstruct path from start to goal using the predecessor map."""
    path: list[GridCell] = [goal]
    current = goal
    while current != start:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path
