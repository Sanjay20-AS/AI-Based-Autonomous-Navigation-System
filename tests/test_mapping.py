"""Unit tests for Phase 3 occupancy grid mapping and coordinate transforms."""

import numpy as np
import pytest

from config.settings import get_default_settings
from mapping import FREE, OCCUPIED, CoordinateTransform, OccupancyGrid
from simulation.obstacles import Obstacle, create_default_obstacles


def test_coordinate_transform_conversions() -> None:
    """World-to-grid, grid-to-world, and cell-center conversions should match."""
    tf = CoordinateTransform(window_width=100, window_height=80, cell_size=20)
    assert tf.rows == 4
    assert tf.cols == 5

    assert tf.world_to_grid(0.0, 0.0) == (0, 0)
    assert tf.world_to_grid(25.0, 45.0) == (2, 1)
    assert tf.grid_to_world(2, 1) == (20.0, 40.0)
    assert tf.grid_to_world_center(2, 1) == (30.0, 50.0)


def test_coordinate_transform_partial_cells() -> None:
    """Non-multiple dimensions should ceil to include partial edge cells."""
    tf = CoordinateTransform(window_width=105, window_height=85, cell_size=20)
    assert tf.rows == 5
    assert tf.cols == 6
    assert tf.world_to_grid(104.0, 84.0) == (4, 5)


@pytest.mark.parametrize(
    ("x", "y"),
    [(-1.0, 10.0), (10.0, -0.5), (100.0, 10.0), (10.0, 80.0)],
)
def test_coordinate_transform_out_of_bounds_world(x: float, y: float) -> None:
    """Out-of-bounds world coordinates should raise ValueError."""
    tf = CoordinateTransform(window_width=100, window_height=80, cell_size=20)
    with pytest.raises(ValueError):
        tf.world_to_grid(x, y)


@pytest.mark.parametrize(("row", "col"), [(-1, 0), (0, -1), (4, 0), (0, 5)])
def test_coordinate_transform_out_of_bounds_grid(row: int, col: int) -> None:
    """Out-of-bounds grid indices should raise ValueError."""
    tf = CoordinateTransform(window_width=100, window_height=80, cell_size=20)
    with pytest.raises(ValueError):
        tf.grid_to_world(row, col)
    with pytest.raises(ValueError):
        tf.grid_to_world_center(row, col)


def test_occupancy_grid_initialization_and_dtype() -> None:
    """OccupancyGrid should initialize a uint8 NumPy array of zeros."""
    grid = OccupancyGrid(window_width=100, window_height=80, cell_size=20)
    arr = grid.get_grid()

    assert isinstance(arr, np.ndarray)
    assert arr.dtype == np.uint8
    assert arr.shape == (4, 5)
    assert np.all(arr == FREE)


def test_occupancy_grid_obstacle_inflation_and_immutability() -> None:
    """Obstacles should be inflated by robot_radius without mutating inputs."""
    obs = Obstacle(x=40.0, y=40.0, width=20.0, height=20.0)
    grid = OccupancyGrid(
        window_width=120,
        window_height=120,
        cell_size=20,
        robot_radius=15.0,
        obstacles=[obs],
    )

    # Original obstacle must remain untouched
    assert (obs.x, obs.y, obs.width, obs.height) == (40.0, 40.0, 20.0, 20.0)

    # Center cell (2, 2) and adjacent inflated cells should be occupied
    assert grid.is_occupied(2, 2)
    assert grid.is_occupied(2, 1)
    assert not grid.is_free(2, 2)


def test_occupancy_grid_boundary_clearance() -> None:
    """Cells within robot_radius of outer walls should be marked occupied."""
    grid = OccupancyGrid(
        window_width=100,
        window_height=100,
        cell_size=20,
        robot_radius=15.0,
        obstacles=[],
    )
    # Edge cell (0, 0) center is (10, 10) < 15 -> occupied
    assert grid.is_occupied(0, 0)
    assert grid.is_occupied(4, 4)
    # Interior cell (2, 2) center is (50, 50) -> free
    assert grid.is_free(2, 2)


def test_occupancy_grid_rebuild_and_bounds_queries() -> None:
    """Rebuilding the grid should clear old obstacles and apply new ones."""
    obs1 = Obstacle(x=40.0, y=40.0, width=20.0, height=20.0)
    obs2 = Obstacle(x=80.0, y=80.0, width=20.0, height=20.0)
    grid = OccupancyGrid(
        window_width=120,
        window_height=120,
        cell_size=20,
        robot_radius=0.0,
        obstacles=[obs1],
    )
    assert grid.is_occupied(2, 2)
    assert grid.is_free(4, 4)

    grid.build([obs2])
    assert grid.is_free(2, 2)
    assert grid.is_occupied(4, 4)

    assert not grid.is_within_bounds(-1, 0)
    with pytest.raises(ValueError):
        grid.is_occupied(10, 10)
    with pytest.raises(ValueError):
        grid.is_free(-1, 0)


def test_occupancy_grid_from_default_settings_keeps_start_and_goal_free() -> None:
    """Default simulation settings and obstacles should leave start and goal free."""
    settings = get_default_settings()
    obstacles = create_default_obstacles(settings)
    grid = OccupancyGrid.from_settings(settings, obstacles=obstacles)

    assert grid.rows == settings.grid_rows
    assert grid.cols == settings.grid_cols

    start_cell = grid.transform.world_to_grid(*settings.robot_start)
    goal_cell = grid.transform.world_to_grid(*settings.goal_position)
    assert grid.is_free(*start_cell)
    assert grid.is_free(*goal_cell)
    assert np.any(grid.get_grid() == OCCUPIED)


def test_occupancy_grid_negative_radius_raises() -> None:
    """Negative robot_radius should raise ValueError."""
    with pytest.raises(ValueError, match="robot_radius"):
        OccupancyGrid(
            window_width=100,
            window_height=100,
            cell_size=20,
            robot_radius=-1.0,
        )


def test_occupancy_grid_zero_radius_detects_small_obstacle() -> None:
    """Zero-radius grid should mark cells intersecting small sub-cell obstacles."""
    # Cell (0, 0) spans [0, 20) x [0, 20) with center (10, 10).
    # Obstacle at (2, 2) with size 4x4 does not cover (10, 10).
    small_obs = Obstacle(x=2.0, y=2.0, width=4.0, height=4.0)
    grid = OccupancyGrid(
        window_width=100,
        window_height=100,
        cell_size=20,
        robot_radius=0.0,
        obstacles=[small_obs],
    )
    assert grid.is_occupied(0, 0)
    assert grid.is_free(0, 1)


@pytest.mark.parametrize(
    ("width", "height", "cell_size"),
    [(0, 100, 20), (100, -10, 20), (100, 100, 0), (100, 100, -5)],
)
def test_coordinate_transform_invalid_dimensions(
    width: int, height: int, cell_size: int
) -> None:
    """Non-positive dimensions or cell_size should raise ValueError."""
    with pytest.raises(ValueError):
        CoordinateTransform(
            window_width=width, window_height=height, cell_size=cell_size
        )


def test_get_grid_returns_readonly_view() -> None:
    """get_grid() should return a read-only view that prevents external mutation."""
    grid = OccupancyGrid(window_width=60, window_height=60, cell_size=20)
    arr = grid.get_grid()

    assert arr.flags.writeable is False
    with pytest.raises(ValueError):
        arr[0, 0] = OCCUPIED


def test_occupancy_grid_from_settings_without_obstacles() -> None:
    """from_settings() with obstacles=None should initialize an all-free grid."""
    settings = get_default_settings()
    grid = OccupancyGrid.from_settings(settings)

    assert grid.rows == settings.grid_rows
    assert grid.cols == settings.grid_cols
    assert np.all(grid.get_grid() == FREE)
