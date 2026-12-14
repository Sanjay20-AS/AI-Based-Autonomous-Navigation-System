"""Differential-drive kinematics and pose integration."""

import math
from dataclasses import dataclass

from config.settings import Settings


def normalize_angle(angle: float) -> float:
    """Normalize an angle in radians to the range [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class DifferentialDriveKinematics:
    """Differential-drive kinematic model in 2D pixel coordinates.

    Heading convention:
        theta = 0.0 points along +x (right), theta = pi/2 points along +y (down).
    """

    wheel_radius: float
    wheel_separation: float

    def __post_init__(self) -> None:
        """Validate wheel geometry parameters."""
        if self.wheel_radius <= 0:
            raise ValueError(
                f"wheel_radius must be positive, got {self.wheel_radius}."
            )
        if self.wheel_separation <= 0:
            raise ValueError(
                f"wheel_separation must be positive, got {self.wheel_separation}."
            )

    @classmethod
    def from_settings(cls, settings: Settings) -> "DifferentialDriveKinematics":
        """Create DifferentialDriveKinematics from centralized Settings."""
        return cls(
            wheel_radius=settings.wheel_radius,
            wheel_separation=settings.wheel_separation,
        )

    def wheel_speeds_to_twist(
        self, omega_left: float, omega_right: float
    ) -> tuple[float, float]:
        """Convert (omega_left, omega_right) rad/s to (linear_v, angular_omega)."""
        r = self.wheel_radius
        v = r * (omega_right + omega_left) / 2.0
        omega = r * (omega_right - omega_left) / self.wheel_separation
        return (v, omega)

    def twist_to_wheel_speeds(
        self, linear_velocity: float, angular_velocity: float
    ) -> tuple[float, float]:
        """Convert (linear_v, angular_omega) to (omega_left, omega_right) rad/s."""
        r = self.wheel_radius
        half_l = self.wheel_separation / 2.0
        omega_left = (linear_velocity - angular_velocity * half_l) / r
        omega_right = (linear_velocity + angular_velocity * half_l) / r
        return (omega_left, omega_right)

    def integrate_pose(
        self,
        x: float,
        y: float,
        theta: float,
        linear_velocity: float,
        angular_velocity: float,
        dt: float,
    ) -> tuple[float, float, float]:
        """Integrate pose (x, y, theta) over elapsed time dt using exact arc."""
        if dt < 0:
            raise ValueError(f"dt must be non-negative, got {dt}.")
        if dt == 0:
            return (x, y, normalize_angle(theta))

        if abs(angular_velocity) < 1e-6:
            new_x = x + linear_velocity * dt * math.cos(theta)
            new_y = y + linear_velocity * dt * math.sin(theta)
            new_theta = normalize_angle(theta)
            return (new_x, new_y, new_theta)

        dtheta = angular_velocity * dt
        radius = linear_velocity / angular_velocity
        new_x = x + radius * (math.sin(theta + dtheta) - math.sin(theta))
        new_y = y - radius * (math.cos(theta + dtheta) - math.cos(theta))
        new_theta = normalize_angle(theta + dtheta)
        return (new_x, new_y, new_theta)
