"""NumPy-based 2D occupancy grid with obstacle inflation and boundary clearance."""

import numpy as np

from config.settings import Settings
from mapping.coordinate_transform import CoordinateTransform
from simulation.obstacles import Obstacle

FREE = 0
OCCUPIED = 1


class OccupancyGrid:
    """2D occupancy grid representing free (0) and occupied (1) cells.

    Attributes:
        transform: CoordinateTransform defining grid dimensions and conversions.
        robot_radius: Clearance radius in pixels used for obstacle/boundary inflation.
    """

    def __init__(
        self,
        window_width: int,
        window_height: int,
        cell_size: int,
        robot_radius: float = 0.0,
        obstacles: list[Obstacle] | None = None,
    ) -> None:
        """Initialize the occupancy grid and optionally populate it with obstacles."""
        if robot_radius < 0:
            raise ValueError(
                f"robot_radius must be non-negative, got {robot_radius}."
            )
        self.transform = CoordinateTransform(
            window_width=window_width,
            window_height=window_height,
            cell_size=cell_size,
        )
        self.robot_radius = float(robot_radius)
        self._grid = np.zeros(
            (self.transform.rows, self.transform.cols), dtype=np.uint8
        )
        if obstacles is not None:
            self.build(obstacles)

    @classmethod
    def from_settings(
        cls,
        settings: Settings,
        obstacles: list[Obstacle] | None = None,
        extra_clearance: float = 0.0,
    ) -> "OccupancyGrid":
        """Create an OccupancyGrid from centralized Settings."""
        if extra_clearance < 0:
            raise ValueError(
                f"extra_clearance must be non-negative, got {extra_clearance}."
            )
        return cls(
            window_width=settings.window_width,
            window_height=settings.window_height,
            cell_size=settings.cell_size,
            robot_radius=settings.robot_radius + extra_clearance,
            obstacles=obstacles,
        )

    @property
    def rows(self) -> int:
        """Return number of rows in the occupancy grid."""
        return self.transform.rows

    @property
    def cols(self) -> int:
        """Return number of columns in the occupancy grid."""
        return self.transform.cols

    def is_within_bounds(self, row: int, col: int) -> bool:
        """Return True if (row, col) is within the occupancy grid bounds."""
        return self.transform.is_within_grid(row, col)

    def is_occupied(self, row: int, col: int) -> bool:
        """Return True if cell (row, col) is occupied.

        Raises:
            ValueError: If (row, col) is out of bounds.
        """
        if not self.is_within_bounds(row, col):
            raise ValueError(
                f"Grid cell ({row}, {col}) out of bounds "
                f"[0, {self.rows}) x [0, {self.cols})."
            )
        return bool(self._grid[row, col] == OCCUPIED)

    def is_free(self, row: int, col: int) -> bool:
        """Return True if cell (row, col) is free.

        Raises:
            ValueError: If (row, col) is out of bounds.
        """
        return not self.is_occupied(row, col)

    def get_grid(self) -> np.ndarray:
        """Return a read-only view of the underlying NumPy occupancy array."""
        view = self._grid.view()
        view.flags.writeable = False
        return view

    def build(self, obstacles: list[Obstacle]) -> None:
        """Rebuild the occupancy grid from static obstacles and boundary clearance."""
        self._grid.fill(FREE)
        self._apply_boundary_clearance()
        for obs in obstacles:
            self._mark_obstacle(obs)

    def _apply_boundary_clearance(self) -> None:
        """Mark cells whose centers are within robot_radius of environment edges."""
        if self.robot_radius <= 0:
            return
        w = self.transform.window_width
        h = self.transform.window_height
        r = self.robot_radius

        for row in range(self.rows):
            for col in range(self.cols):
                cx, cy = self.transform.grid_to_world_center(row, col)
                if cx < r or cx > (w - r) or cy < r or cy > (h - r):
                    self._grid[row, col] = OCCUPIED

    def _mark_obstacle(self, obs: Obstacle) -> None:
        """Mark cells overlapping the obstacle inflated by robot_radius."""
        cell = self.transform.cell_size
        r = self.robot_radius

        min_col = max(0, int((obs.x - r) // cell))
        max_col = min(self.cols - 1, int((obs.x + obs.width + r) // cell))
        min_row = max(0, int((obs.y - r) // cell))
        max_row = min(self.rows - 1, int((obs.y + obs.height + r) // cell))

        for row in range(min_row, max_row + 1):
            for col in range(min_col, max_col + 1):
                if r == 0.0:
                    cell_x1 = col * cell
                    cell_y1 = row * cell
                    cell_x2 = cell_x1 + cell
                    cell_y2 = cell_y1 + cell
                    if (
                        obs.x < cell_x2
                        and (obs.x + obs.width) > cell_x1
                        and obs.y < cell_y2
                        and (obs.y + obs.height) > cell_y1
                    ):
                        self._grid[row, col] = OCCUPIED
                else:
                    cx, cy = self.transform.grid_to_world_center(row, col)
                    if obs.contains_circle(cx, cy, r):
                        self._grid[row, col] = OCCUPIED
