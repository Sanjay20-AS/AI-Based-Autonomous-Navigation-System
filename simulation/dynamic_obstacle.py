"""Dynamic rectangular obstacle representation with boundary reflection."""

import math
from dataclasses import dataclass

from simulation.obstacles import Obstacle


@dataclass
class DynamicObstacle:
    """Moving axis-aligned rectangular obstacle with deterministic reflection."""

    x: float
    y: float
    width: float
    height: float
    vx: float
    vy: float
    min_x: float
    max_x: float
    min_y: float
    max_y: float
    initial_x: float = 0.0
    initial_y: float = 0.0
    initial_vx: float = 0.0
    initial_vy: float = 0.0

    def __post_init__(self) -> None:
        """Validate dimensions, movement bounds, and record initial state."""
        if self.width <= 0 or self.height <= 0:
            raise ValueError(
                "Obstacle dimensions must be positive, "
                f"got ({self.width}, {self.height})."
            )
        if self.min_x < 0 or self.min_y < 0:
            raise ValueError("Movement bounds min_x and min_y must be non-negative.")
        if self.max_x - self.min_x < self.width:
            raise ValueError("Horizontal movement range is smaller than width.")
        if self.max_y - self.min_y < self.height:
            raise ValueError("Vertical movement range is smaller than height.")
        if not (self.min_x <= self.x <= self.max_x - self.width):
            raise ValueError("Initial x is outside allowed movement bounds.")
        if not (self.min_y <= self.y <= self.max_y - self.height):
            raise ValueError("Initial y is outside allowed movement bounds.")

        self.initial_x = self.x
        self.initial_y = self.y
        self.initial_vx = self.vx
        self.initial_vy = self.vy

    def to_obstacle(self) -> Obstacle:
        """Return an immutable Obstacle snapshot of the current geometry."""
        return Obstacle(x=self.x, y=self.y, width=self.width, height=self.height)

    def contains_circle(self, cx: float, cy: float, radius: float) -> bool:
        """Return True if a circle at (cx, cy) with radius overlaps this obstacle."""
        return self.to_obstacle().contains_circle(cx, cy, radius)

    def _intersects_any(self, static_obstacles: list[Obstacle]) -> bool:
        """Return True if current rect intersects any static obstacle."""
        for obs in static_obstacles:
            if (
                self.x < obs.x + obs.width
                and self.x + self.width > obs.x
                and self.y < obs.y + obs.height
                and self.y + self.height > obs.y
            ):
                return True
        return False

    def step(
        self,
        dt: float,
        static_obstacles: list[Obstacle] | None = None,
    ) -> None:
        """Advance obstacle position by dt seconds with substepped reflection."""
        if dt < 0:
            raise ValueError(f"dt must be non-negative, got {dt}.")
        if dt == 0 or (self.vx == 0 and self.vy == 0):
            return

        dist = math.hypot(self.vx * dt, self.vy * dt)
        substeps = max(1, math.ceil(dist / 4.0))
        sub_dt = dt / substeps
        statics = static_obstacles or []

        for _ in range(substeps):
            prev_x, prev_y = self.x, self.y
            self.x += self.vx * sub_dt
            self.y += self.vy * sub_dt

            if self.x < self.min_x:
                self.x = self.min_x
                self.vx = -self.vx
            elif self.x + self.width > self.max_x:
                self.x = self.max_x - self.width
                self.vx = -self.vx

            if self.y < self.min_y:
                self.y = self.min_y
                self.vy = -self.vy
            elif self.y + self.height > self.max_y:
                self.y = self.max_y - self.height
                self.vy = -self.vy

            if statics and self._intersects_any(statics):
                self.x = prev_x
                self.y = prev_y
                self.vx = -self.vx
                self.vy = -self.vy

    def reset(self) -> None:
        """Restore the obstacle to its initial position and velocity."""
        self.x = self.initial_x
        self.y = self.initial_y
        self.vx = self.initial_vx
        self.vy = self.initial_vy
