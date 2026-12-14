"""Coordinate transformation utilities between world (pixels) and grid (row, col)."""

import math
from dataclasses import dataclass

from config.settings import Settings


@dataclass(frozen=True)
class CoordinateTransform:
    """Converts between 2D world coordinates (x, y) and grid indices (row, col).

    Convention:
        - World coordinates: (x, y) in pixels, origin at top-left.
        - Grid coordinates: (row, col), where row corresponds to y and col to x.
    """

    window_width: int
    window_height: int
    cell_size: int

    def __post_init__(self) -> None:
        """Validate environment dimensions and cell size."""
        if self.window_width <= 0 or self.window_height <= 0:
            raise ValueError(
                "Window dimensions must be positive, "
                f"got ({self.window_width}, {self.window_height})."
            )
        if self.cell_size <= 0:
            raise ValueError(f"cell_size must be positive, got {self.cell_size}.")

    @classmethod
    def from_settings(cls, settings: Settings) -> "CoordinateTransform":
        """Create a CoordinateTransform from centralized Settings."""
        return cls(
            window_width=settings.window_width,
            window_height=settings.window_height,
            cell_size=settings.cell_size,
        )

    @property
    def rows(self) -> int:
        """Number of grid rows covering window_height (including partial cells)."""
        return math.ceil(self.window_height / self.cell_size)

    @property
    def cols(self) -> int:
        """Number of grid columns covering window_width (including partial cells)."""
        return math.ceil(self.window_width / self.cell_size)

    def is_within_world(self, x: float, y: float) -> bool:
        """Return True if (x, y) lies within [0, window_width) x [0, window_height)."""
        return 0.0 <= x < self.window_width and 0.0 <= y < self.window_height

    def is_within_grid(self, row: int, col: int) -> bool:
        """Return True if (row, col) is a valid grid cell index."""
        return 0 <= row < self.rows and 0 <= col < self.cols

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        """Convert world coordinates (x, y) to grid indices (row, col).

        Raises:
            ValueError: If (x, y) is outside [0, window_width) x [0, window_height).
        """
        if not self.is_within_world(x, y):
            raise ValueError(
                f"World coordinates ({x}, {y}) out of bounds "
                f"[0, {self.window_width}) x [0, {self.window_height})."
            )
        row = int(y // self.cell_size)
        col = int(x // self.cell_size)
        return (row, col)

    def grid_to_world(self, row: int, col: int) -> tuple[float, float]:
        """Convert grid indices (row, col) to top-left world coordinates (x, y).

        Raises:
            ValueError: If (row, col) is outside the grid bounds.
        """
        if not self.is_within_grid(row, col):
            raise ValueError(
                f"Grid coordinates ({row}, {col}) out of bounds "
                f"[0, {self.rows}) x [0, {self.cols})."
            )
        return (float(col * self.cell_size), float(row * self.cell_size))

    def grid_to_world_center(self, row: int, col: int) -> tuple[float, float]:
        """Convert grid indices (row, col) to the cell center (x, y) in pixels.

        Raises:
            ValueError: If (row, col) is outside the grid bounds.
        """
        x, y = self.grid_to_world(row, col)
        half = self.cell_size / 2.0
        return (x + half, y + half)
