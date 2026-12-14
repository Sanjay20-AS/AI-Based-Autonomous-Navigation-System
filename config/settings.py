"""Centralized configuration and validation for the autonomous navigation system."""

from dataclasses import dataclass, field


def _default_colors() -> dict[str, tuple[int, int, int]]:
    """Return the default RGB color palette for 2D visualization."""
    return {
        "background": (245, 245, 245),
        "grid_line": (210, 210, 210),
        "obstacle": (40, 40, 40),
        "dynamic_obstacle": (200, 60, 60),
        "robot": (30, 120, 220),
        "goal": (40, 180, 90),
        "path": (230, 140, 30),
    }


@dataclass(frozen=True)
class Settings:
    """Application-wide configuration settings for the 2D navigation system.

    Attributes:
        app_name: Display name of the application.
        window_width: Simulation window width in pixels.
        window_height: Simulation window height in pixels.
        grid_rows: Number of rows in the occupancy grid.
        grid_cols: Number of columns in the occupancy grid.
        cell_size: Size of each grid cell in pixels.
        fps: Target rendering and simulation frame rate.
        robot_start: Initial (x, y) position of the robot in pixels.
        goal_position: Target (x, y) goal position in pixels.
        robot_speed: Linear speed of the robot in pixels per second.
        robot_radius: Collision radius of the robot in pixels.
        colors: Mapping of visualization element names to RGB tuples.
    """

    app_name: str = "AI-Based Autonomous Navigation System"
    window_width: int = 800
    window_height: int = 600
    grid_rows: int = 30
    grid_cols: int = 40
    cell_size: int = 20
    fps: int = 60
    robot_start: tuple[float, float] = (60.0, 60.0)
    goal_position: tuple[float, float] = (740.0, 540.0)
    robot_speed: float = 120.0
    robot_radius: float = 10.0
    wheel_radius: float = 5.0
    wheel_separation: float = 20.0
    max_linear_speed: float = 120.0
    max_angular_speed: float = 3.0
    waypoint_tolerance: float = 10.0
    controller_linear_gain: float = 2.0
    controller_angular_gain: float = 4.0
    collision_step_size: float = 4.0
    dynamic_obstacle_speed: float = 40.0
    route_safety_clearance: float = 4.0
    replan_cooldown_seconds: float = 0.25
    colors: dict[str, tuple[int, int, int]] = field(default_factory=_default_colors)

    def __post_init__(self) -> None:
        """Validate configuration values upon instantiation."""
        self.validate()

    def validate(self) -> None:
        """Validate all configuration parameters.

        Raises:
            ValueError: If any dimension, grid size, or robot parameter is invalid.
        """
        if not self.app_name.strip():
            raise ValueError("app_name must be a non-empty string.")

        if self.window_width <= 0 or self.window_height <= 0:
            raise ValueError(
                f"Window dimensions must be positive, got "
                f"({self.window_width}, {self.window_height})."
            )

        if self.grid_rows <= 0 or self.grid_cols <= 0:
            raise ValueError(
                f"Grid dimensions must be positive, got "
                f"({self.grid_rows}, {self.grid_cols})."
            )

        if self.cell_size <= 0:
            raise ValueError(f"cell_size must be positive, got {self.cell_size}.")

        if self.fps <= 0:
            raise ValueError(f"fps must be positive, got {self.fps}.")

        if self.robot_speed <= 0:
            raise ValueError(f"robot_speed must be positive, got {self.robot_speed}.")

        if self.robot_radius <= 0:
            raise ValueError(f"robot_radius must be positive, got {self.robot_radius}.")

        positive_fields = (
            ("wheel_radius", self.wheel_radius),
            ("wheel_separation", self.wheel_separation),
            ("max_linear_speed", self.max_linear_speed),
            ("max_angular_speed", self.max_angular_speed),
            ("waypoint_tolerance", self.waypoint_tolerance),
            ("controller_linear_gain", self.controller_linear_gain),
            ("controller_angular_gain", self.controller_angular_gain),
            ("collision_step_size", self.collision_step_size),
            ("dynamic_obstacle_speed", self.dynamic_obstacle_speed),
            ("route_safety_clearance", self.route_safety_clearance),
            ("replan_cooldown_seconds", self.replan_cooldown_seconds),
        )
        for name, value in positive_fields:
            if value <= 0:
                raise ValueError(f"{name} must be positive, got {value}.")

        self._validate_point("robot_start", self.robot_start)
        self._validate_point("goal_position", self.goal_position)

    def _validate_point(self, name: str, point: tuple[float, float]) -> None:
        """Ensure a 2D point lies within the configured window bounds."""
        x, y = point
        if not (0.0 <= x <= self.window_width and 0.0 <= y <= self.window_height):
            raise ValueError(
                f"{name} {point} must be within window bounds "
                f"[0, {self.window_width}] x [0, {self.window_height}]."
            )


def get_default_settings() -> Settings:
    """Return a validated default Settings instance."""
    return Settings()
