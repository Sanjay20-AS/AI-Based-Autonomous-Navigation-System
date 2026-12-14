"""Proportional waypoint-following controller for differential-drive robots."""

import math
from dataclasses import dataclass

from config.settings import Settings


def _normalize_angle(angle: float) -> float:
    """Normalize an angle in radians to the range [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class WaypointController:
    """Computes (linear_velocity, angular_velocity) toward a 2D target waypoint."""

    max_linear_speed: float
    max_angular_speed: float
    linear_gain: float
    angular_gain: float
    alignment_threshold: float = math.pi / 3.0

    def __post_init__(self) -> None:
        """Validate controller gains and velocity limits."""
        for name, val in (
            ("max_linear_speed", self.max_linear_speed),
            ("max_angular_speed", self.max_angular_speed),
            ("linear_gain", self.linear_gain),
            ("angular_gain", self.angular_gain),
            ("alignment_threshold", self.alignment_threshold),
        ):
            if val <= 0:
                raise ValueError(f"{name} must be positive, got {val}.")

    @classmethod
    def from_settings(cls, settings: Settings) -> "WaypointController":
        """Create a WaypointController from centralized Settings."""
        return cls(
            max_linear_speed=settings.max_linear_speed,
            max_angular_speed=settings.max_angular_speed,
            linear_gain=settings.controller_linear_gain,
            angular_gain=settings.controller_angular_gain,
        )

    def compute_control(
        self,
        robot_x: float,
        robot_y: float,
        robot_heading: float,
        target_x: float,
        target_y: float,
    ) -> tuple[float, float]:
        """Compute bounded (linear_velocity, angular_velocity) commands."""
        dx = target_x - robot_x
        dy = target_y - robot_y
        distance = math.hypot(dx, dy)
        if distance < 1e-9:
            return (0.0, 0.0)

        desired_heading = math.atan2(dy, dx)
        heading_error = _normalize_angle(desired_heading - robot_heading)

        raw_omega = self.angular_gain * heading_error
        angular_velocity = max(
            -self.max_angular_speed, min(self.max_angular_speed, raw_omega)
        )

        if abs(heading_error) > self.alignment_threshold:
            linear_velocity = 0.0
        else:
            raw_v = min(self.max_linear_speed, self.linear_gain * distance)
            linear_velocity = raw_v * max(0.0, math.cos(heading_error))

        return (linear_velocity, angular_velocity)
