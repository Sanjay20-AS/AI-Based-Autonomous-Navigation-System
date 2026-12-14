"""Manager for collections of dynamic obstacles."""

from config.settings import Settings
from simulation.dynamic_obstacle import DynamicObstacle
from simulation.obstacles import Obstacle


class DynamicObstacleManager:
    """Maintains, updates, and resets dynamic obstacles in the simulation."""

    def __init__(self, obstacles: list[DynamicObstacle] | None = None) -> None:
        """Initialize the manager with an optional list of DynamicObstacle."""
        self.obstacles: list[DynamicObstacle] = list(obstacles or [])

    def update(
        self,
        dt: float,
        static_obstacles: list[Obstacle] | None = None,
    ) -> None:
        """Advance all dynamic obstacles by elapsed time dt (seconds)."""
        for obs in self.obstacles:
            obs.step(dt, static_obstacles=static_obstacles)

    def reset(self) -> None:
        """Reset all dynamic obstacles to their initial positions and velocities."""
        for obs in self.obstacles:
            obs.reset()

    def as_obstacles(self) -> list[Obstacle]:
        """Return current dynamic obstacle geometries as Obstacle instances."""
        return [obs.to_obstacle() for obs in self.obstacles]

    def overlaps_circle(self, cx: float, cy: float, radius: float) -> bool:
        """Return True if any dynamic obstacle overlaps the given circle."""
        return any(
            obs.contains_circle(cx, cy, radius) for obs in self.obstacles
        )


def create_default_dynamic_obstacles(settings: Settings) -> list[DynamicObstacle]:
    """Create a deterministic default set of patrolling dynamic obstacles."""
    speed = settings.dynamic_obstacle_speed
    w = float(settings.window_width)
    h = float(settings.window_height)

    return [
        DynamicObstacle(
            x=260.0,
            y=140.0,
            width=30.0,
            height=30.0,
            vx=0.0,
            vy=speed,
            min_x=240.0,
            max_x=320.0,
            min_y=60.0,
            max_y=min(380.0, h - 20.0),
        ),
        DynamicObstacle(
            x=420.0,
            y=320.0,
            width=30.0,
            height=30.0,
            vx=speed,
            vy=0.0,
            min_x=400.0,
            max_x=min(560.0, w - 20.0),
            min_y=300.0,
            max_y=360.0,
        ),
    ]
