"""Unit tests for Phase 4 A* and Dijkstra path-planning algorithms."""

import math

import pytest

from mapping import OccupancyGrid
from planning import (
    SQRT2,
    PathPlanner,
    PathPlanningResult,
    manhattan_distance,
    octile_distance,
)
from simulation.obstacles import Obstacle


def _make_grid(
    rows: int,
    cols: int,
    blocked: list[tuple[int, int]] | None = None,
    cell_size: int = 10,
) -> OccupancyGrid:
    """Create a deterministic OccupancyGrid with specific blocked (row, col) cells."""
    obstacles = [
        Obstacle(
            x=float(c * cell_size),
            y=float(r * cell_size),
            width=float(cell_size),
            height=float(cell_size),
        )
        for r, c in (blocked or [])
    ]
    return OccupancyGrid(
        window_width=cols * cell_size,
        window_height=rows * cell_size,
        cell_size=cell_size,
        robot_radius=0.0,
        obstacles=obstacles,
    )


def _assert_valid_path(
    grid: OccupancyGrid,
    result: PathPlanningResult,
    start: tuple[int, int],
    goal: tuple[int, int],
    allow_diagonal: bool,
) -> None:
    """Verify path endpoints, bounds, free cells, legal moves, and total cost."""
    assert result.found is True
    assert result.path[0] == start
    assert result.path[-1] == goal
    assert result.duration_seconds >= 0.0

    computed_cost = 0.0
    for idx, (r, c) in enumerate(result.path):
        assert grid.is_within_bounds(r, c)
        assert grid.is_free(r, c)
        if idx > 0:
            pr, pc = result.path[idx - 1]
            dr, dc = abs(r - pr), abs(c - pc)
            assert max(dr, dc) == 1
            if not allow_diagonal:
                assert dr + dc == 1
            if dr == 1 and dc == 1:
                assert grid.is_free(pr, c)
                assert grid.is_free(r, pc)
                computed_cost += SQRT2
            else:
                computed_cost += 1.0

    assert math.isclose(result.cost, computed_cost, rel_tol=1e-9, abs_tol=1e-9)


def test_heuristics_values() -> None:
    """Manhattan and Octile heuristics should match expected distances."""
    assert manhattan_distance((0, 0), (3, 4)) == 7.0
    assert math.isclose(octile_distance((0, 0), (3, 4)), 3 * SQRT2 + 1.0)


@pytest.mark.parametrize("algorithm", ["astar", "dijkstra"])
@pytest.mark.parametrize("mode", ["4dir", "8dir"])
def test_straight_path_and_start_equals_goal(algorithm: str, mode: str) -> None:
    """Both algorithms should find straight paths and handle start == goal."""
    grid = _make_grid(5, 5)
    planner = PathPlanner(algorithm=algorithm, movement_mode=mode)
    allow_diag = mode == "8dir"

    res_same = planner.plan(grid, (2, 2), (2, 2))
    _assert_valid_path(grid, res_same, (2, 2), (2, 2), allow_diag)
    assert res_same.cost == 0.0

    res_line = planner.plan(grid, (0, 0), (0, 4))
    _assert_valid_path(grid, res_line, (0, 0), (0, 4), allow_diag)
    assert math.isclose(res_line.cost, 4.0)


@pytest.mark.parametrize("algorithm", ["astar", "dijkstra"])
def test_diagonal_movement_cost_and_corner_cutting(algorithm: str) -> None:
    """8-dir mode should use sqrt(2) for diagonals and never cut corners."""
    # Open 3x3 diagonal: cost = 2 * sqrt(2)
    open_grid = _make_grid(3, 3)
    planner = PathPlanner(algorithm=algorithm, movement_mode="8dir")
    res_open = planner.plan(open_grid, (0, 0), (2, 2))
    _assert_valid_path(open_grid, res_open, (0, 0), (2, 2), True)
    assert math.isclose(res_open.cost, 2.0 * SQRT2)

    # Corner-cutting test: (0, 1) and (1, 0) blocked -> (0, 0) cannot reach (1, 1)
    blocked_grid = _make_grid(3, 3, blocked=[(0, 1), (1, 0)])
    res_blocked = planner.plan(blocked_grid, (0, 0), (1, 1))
    assert res_blocked.found is False
    assert res_blocked.path == []


@pytest.mark.parametrize("mode", ["4dir", "8dir"])
def test_detour_and_cross_algorithm_consistency(mode: str) -> None:
    """A* and Dijkstra should agree on optimal cost around obstacles."""
    grid = _make_grid(5, 5, blocked=[(1, 2), (2, 2), (3, 2)])
    allow_diag = mode == "8dir"

    res_a = PathPlanner("astar", mode).plan(grid, (2, 0), (2, 4))
    res_d = PathPlanner("dijkstra", mode).plan(grid, (2, 0), (2, 4))

    _assert_valid_path(grid, res_a, (2, 0), (2, 4), allow_diag)
    _assert_valid_path(grid, res_d, (2, 0), (2, 4), allow_diag)
    assert math.isclose(res_a.cost, res_d.cost, rel_tol=1e-9)


@pytest.mark.parametrize("algorithm", ["astar", "dijkstra"])
def test_unreachable_goal(algorithm: str) -> None:
    """Unreachable goal should return found=False and empty path."""
    grid = _make_grid(4, 4, blocked=[(0, 2), (1, 2), (2, 2), (3, 2)])
    res = PathPlanner(algorithm, "8dir").plan(grid, (0, 0), (0, 3))
    assert res.found is False
    assert res.path == []
    assert res.cost == 0.0


@pytest.mark.parametrize("algorithm", ["astar", "dijkstra"])
def test_invalid_or_occupied_endpoints_raise(algorithm: str) -> None:
    """Occupied or out-of-bounds start/goal should raise ValueError."""
    grid = _make_grid(4, 4, blocked=[(0, 0), (3, 3)])
    planner = PathPlanner(algorithm, "4dir")

    with pytest.raises(ValueError, match="occupied"):
        planner.plan(grid, (0, 0), (1, 1))
    with pytest.raises(ValueError, match="occupied"):
        planner.plan(grid, (1, 1), (3, 3))
    with pytest.raises(ValueError, match="out of bounds"):
        planner.plan(grid, (-1, 0), (1, 1))
    with pytest.raises(ValueError, match="out of bounds"):
        planner.plan(grid, (1, 1), (4, 0))


def test_non_square_and_1d_grids() -> None:
    """Planners should work on 1xN, Nx1, and rectangular grids."""
    row_grid = _make_grid(1, 5)
    res_row = PathPlanner("astar", "8dir").plan(row_grid, (0, 0), (0, 4))
    _assert_valid_path(row_grid, res_row, (0, 0), (0, 4), True)

    col_grid = _make_grid(5, 1)
    res_col = PathPlanner("dijkstra", "4dir").plan(col_grid, (0, 0), (4, 0))
    _assert_valid_path(col_grid, res_col, (0, 0), (4, 0), False)


def test_invalid_planner_configuration() -> None:
    """Unsupported algorithm or movement mode should raise ValueError."""
    with pytest.raises(ValueError, match="Unsupported algorithm"):
        PathPlanner(algorithm="bfs")
    with pytest.raises(ValueError, match="Unsupported movement_mode"):
        PathPlanner(movement_mode="6dir")
