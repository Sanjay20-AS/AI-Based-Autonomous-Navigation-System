"""Virtual robot state representation for the 2D simulation."""

from dataclasses import dataclass

from config.settings import Settings


@dataclass
class Robot:
    """Represents a differential-drive robot in 2D space.

    Attributes:
        x: Current x-coordinate in pixels.
        y: Current y-coordinate in pixels.
        radius: Collision and rendering radius in pixels.
        heading: Forward orientation in radians (0.0 points along +x).
        color: RGB color tuple for rendering.
        initial_x: Initial x-coordinate for reset.
        initial_y: Initial y-coordinate for reset.
        initial_heading: Initial heading in radians for reset.
    """

    x: float
    y: float
    radius: float
    heading: float = 0.0
    color: tuple[int, int, int] = (30, 120, 220)
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0
    omega_left: float = 0.0
    omega_right: float = 0.0
    initial_x: float = 0.0
    initial_y: float = 0.0
    initial_heading: float = 0.0

    @classmethod
    def from_settings(cls, settings: Settings, heading: float = 0.0) -> "Robot":
        """Create a Robot initialized from centralized Settings."""
        start_x, start_y = settings.robot_start
        return cls(
            x=start_x,
            y=start_y,
            radius=settings.robot_radius,
            heading=heading,
            color=settings.colors.get("robot", (30, 120, 220)),
            initial_x=start_x,
            initial_y=start_y,
            initial_heading=heading,
        )

    @property
    def position(self) -> tuple[float, float]:
        """Return the current (x, y) position of the robot."""
        return (self.x, self.y)

    def reset(self) -> None:
        """Restore the robot to its initial position, heading, and zero velocity."""
        self.x = self.initial_x
        self.y = self.initial_y
        self.heading = self.initial_heading
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.omega_left = 0.0
        self.omega_right = 0.0
