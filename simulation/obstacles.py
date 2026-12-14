"""Static rectangular obstacle definitions and deterministic layout."""

from dataclasses import dataclass

from config.settings import Settings


@dataclass(frozen=True)
class Obstacle:
    """Axis-aligned rectangular obstacle in 2D pixel coordinates.

    Attributes:
        x: Left edge x-coordinate in pixels.
        y: Top edge y-coordinate in pixels.
        width: Rectangle width in pixels.
        height: Rectangle height in pixels.
    """

    x: float
    y: float
    width: float
    height: float

    def __post_init__(self) -> None:
        """Validate obstacle dimensions."""
        if self.width <= 0 or self.height <= 0:
            raise ValueError(
                "Obstacle dimensions must be positive, "
                f"got ({self.width}, {self.height})."
            )

    def contains_circle(self, cx: float, cy: float, radius: float) -> bool:
        """Return True if a circle at (cx, cy) with radius overlaps this obstacle."""
        closest_x = max(self.x, min(cx, self.x + self.width))
        closest_y = max(self.y, min(cy, self.y + self.height))
        dx = cx - closest_x
        dy = cy - closest_y
        return (dx * dx + dy * dy) <= (radius * radius)

    def is_within_bounds(self, width: int, height: int) -> bool:
        """Return True if the obstacle lies within [0, width] x [0, height]."""
        return (
            self.x >= 0
            and self.y >= 0
            and (self.x + self.width) <= width
            and (self.y + self.height) <= height
        )


def create_default_obstacles(settings: Settings) -> list[Obstacle]:
    """Create a deterministic static obstacle layout within window bounds.

    Obstacles are placed away from the configured robot start and goal positions.
    """
    candidates = [
        Obstacle(x=180.0, y=80.0, width=40.0, height=220.0),
        Obstacle(x=340.0, y=260.0, width=40.0, height=240.0),
        Obstacle(x=500.0, y=100.0, width=40.0, height=200.0),
        Obstacle(x=240.0, y=420.0, width=140.0, height=40.0),
        Obstacle(x=580.0, y=340.0, width=120.0, height=40.0),
    ]

    rx, ry = settings.robot_start
    gx, gy = settings.goal_position
    clearance = settings.robot_radius * 1.5

    valid_obstacles: list[Obstacle] = []
    for obs in candidates:
        if not obs.is_within_bounds(settings.window_width, settings.window_height):
            continue
        if obs.contains_circle(rx, ry, clearance):
            continue
        if obs.contains_circle(gx, gy, clearance):
            continue
        valid_obstacles.append(obs)

    return valid_obstacles
