"""Route safety monitoring against dynamic obstacles."""

import math
from dataclasses import dataclass

from config.settings import Settings
from simulation.obstacles import Obstacle


@dataclass(frozen=True)
class RouteCheckResult:
    """Result of checking remaining waypoints against dynamic obstacles."""

    blocked: bool
    reason: str


class ObstacleMonitor:
    """Checks whether remaining route segments are safe from dynamic obstacles."""

    def __init__(
        self,
        robot_radius: float,
        safety_clearance: float = 4.0,
        step_size: float = 4.0,
    ) -> None:
        """Initialize the route monitor with robot footprint and clearance."""
        if robot_radius <= 0:
            raise ValueError(f"robot_radius must be positive, got {robot_radius}.")
        if safety_clearance < 0:
            raise ValueError(
                f"safety_clearance must be non-negative, got {safety_clearance}."
            )
        if step_size <= 0:
            raise ValueError(f"step_size must be positive, got {step_size}.")
        self.robot_radius = robot_radius
        self.safety_clearance = safety_clearance
        self.step_size = step_size

    @classmethod
    def from_settings(cls, settings: Settings) -> "ObstacleMonitor":
        """Create an ObstacleMonitor from centralized Settings."""
        return cls(
            robot_radius=settings.robot_radius,
            safety_clearance=settings.route_safety_clearance,
            step_size=settings.collision_step_size,
        )

    def check_route(
        self,
        robot_x: float,
        robot_y: float,
        remaining_waypoints: list[tuple[float, float]],
        dynamic_obstacles: list[Obstacle],
    ) -> RouteCheckResult:
        """Check if any remaining route segment is blocked by dynamic obstacles."""
        if not remaining_waypoints or not dynamic_obstacles:
            return RouteCheckResult(blocked=False, reason="clear")

        clearance_radius = self.robot_radius + self.safety_clearance
        points = [(robot_x, robot_y)] + remaining_waypoints

        for i in range(len(points) - 1):
            x0, y0 = points[i]
            x1, y1 = points[i + 1]
            dist = math.hypot(x1 - x0, y1 - y0)
            steps = max(1, math.ceil(dist / self.step_size))
            for s in range(steps + 1):
                t = s / steps
                sx = x0 + (x1 - x0) * t
                sy = y0 + (y1 - y0) * t
                for obs in dynamic_obstacles:
                    if obs.contains_circle(sx, sy, clearance_radius):
                        return RouteCheckResult(
                            blocked=True,
                            reason="dynamic_obstacle_blocking_route",
                        )

        return RouteCheckResult(blocked=False, reason="clear")
