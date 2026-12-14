"""Path-following manager with swept-motion static collision safety."""

import math
from enum import StrEnum

from config.settings import Settings
from control.waypoint_controller import WaypointController
from mapping.coordinate_transform import CoordinateTransform
from planning.heuristics import GridCell
from simulation.kinematics import DifferentialDriveKinematics
from simulation.obstacles import Obstacle
from simulation.robot import Robot


class NavigationState(StrEnum):
    """Execution state of the autonomous path follower."""

    IDLE = "IDLE"
    FOLLOWING = "FOLLOWING"
    GOAL_REACHED = "GOAL_REACHED"
    BLOCKED = "BLOCKED"


class PathFollower:
    """Converts a grid path to world waypoints and drives the robot safely."""

    def __init__(
        self,
        transform: CoordinateTransform,
        controller: WaypointController,
        kinematics: DifferentialDriveKinematics,
        obstacles: list[Obstacle],
        waypoint_tolerance: float = 10.0,
        collision_step_size: float = 4.0,
    ) -> None:
        """Initialize the path follower."""
        if waypoint_tolerance <= 0:
            raise ValueError(
                f"waypoint_tolerance must be positive, got {waypoint_tolerance}."
            )
        if collision_step_size <= 0:
            raise ValueError(
                f"collision_step_size must be positive, got {collision_step_size}."
            )
        self.transform = transform
        self.controller = controller
        self.kinematics = kinematics
        self.obstacles = obstacles
        self.dynamic_obstacles: list[Obstacle] = []
        self.waypoint_tolerance = waypoint_tolerance
        self.collision_step_size = collision_step_size

        self.waypoints: list[tuple[float, float]] = []
        self.current_index: int = 0
        self.state: NavigationState = NavigationState.IDLE

    @classmethod
    def from_settings(
        cls,
        settings: Settings,
        obstacles: list[Obstacle],
    ) -> "PathFollower":
        """Create a PathFollower from centralized Settings and static obstacles."""
        return cls(
            transform=CoordinateTransform.from_settings(settings),
            controller=WaypointController.from_settings(settings),
            kinematics=DifferentialDriveKinematics.from_settings(settings),
            obstacles=obstacles,
            waypoint_tolerance=settings.waypoint_tolerance,
            collision_step_size=settings.collision_step_size,
        )

    def set_path(
        self,
        grid_path: list[GridCell],
        goal_position: tuple[float, float] | None = None,
    ) -> None:
        """Convert a grid path into world waypoints and begin following."""
        if not grid_path:
            self.waypoints = []
            self.current_index = 0
            self.state = NavigationState.BLOCKED
            return

        waypoints = [
            self.transform.grid_to_world_center(row, col)
            for row, col in grid_path
        ]
        if goal_position is not None and self.transform.is_within_world(
            *goal_position
        ):
            waypoints[-1] = goal_position

        self.waypoints = waypoints
        self.current_index = 0
        self.state = NavigationState.FOLLOWING

    def reset(self) -> None:
        """Reset waypoint progress to the start of the current path."""
        self.current_index = 0
        self.state = (
            NavigationState.FOLLOWING if self.waypoints else NavigationState.IDLE
        )

    @property
    def remaining_waypoints(self) -> list[tuple[float, float]]:
        """Return the unvisited waypoints starting from current_index."""
        return self.waypoints[self.current_index :]

    def set_dynamic_obstacles(self, dynamic_obstacles: list[Obstacle]) -> None:
        """Update the current dynamic obstacle geometries for collision checks."""
        self.dynamic_obstacles = dynamic_obstacles

    def is_pose_safe(self, x: float, y: float, radius: float) -> bool:
        """Return True if a circular robot at (x, y) is within bounds and free."""
        w = self.transform.window_width
        h = self.transform.window_height
        if x < radius or x > (w - radius) or y < radius or y > (h - radius):
            return False
        if any(obs.contains_circle(x, y, radius) for obs in self.obstacles):
            return False
        return all(
            not obs.contains_circle(x, y, radius) for obs in self.dynamic_obstacles
        )

    def _is_segment_safe(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        radius: float,
    ) -> bool:
        """Check swept-motion safety along the segment from (x0, y0) to (x1, y1)."""
        dist = math.hypot(x1 - x0, y1 - y0)
        steps = max(1, math.ceil(dist / self.collision_step_size))
        for i in range(1, steps + 1):
            t = i / steps
            sx = x0 + (x1 - x0) * t
            sy = y0 + (y1 - y0) * t
            if not self.is_pose_safe(sx, sy, radius):
                return False
        return True

    def _stop_robot(self, robot: Robot) -> None:
        """Zero out robot velocities."""
        robot.linear_velocity = 0.0
        robot.angular_velocity = 0.0
        robot.omega_left = 0.0
        robot.omega_right = 0.0

    def update(self, robot: Robot, dt: float) -> NavigationState:
        """Advance the robot along the path for elapsed time dt (seconds)."""
        if dt < 0:
            raise ValueError(f"dt must be non-negative, got {dt}.")

        if self.state != NavigationState.FOLLOWING:
            self._stop_robot(robot)
            return self.state

        while self.current_index < len(self.waypoints):
            tx, ty = self.waypoints[self.current_index]
            if math.hypot(tx - robot.x, ty - robot.y) <= self.waypoint_tolerance:
                self.current_index += 1
            else:
                break

        if self.current_index >= len(self.waypoints):
            self._stop_robot(robot)
            self.state = NavigationState.GOAL_REACHED
            return self.state

        tx, ty = self.waypoints[self.current_index]
        v, omega = self.controller.compute_control(
            robot.x, robot.y, robot.heading, tx, ty
        )
        new_x, new_y, new_theta = self.kinematics.integrate_pose(
            robot.x, robot.y, robot.heading, v, omega, dt
        )

        if not self._is_segment_safe(robot.x, robot.y, new_x, new_y, robot.radius):
            self._stop_robot(robot)
            self.state = NavigationState.BLOCKED
            return self.state

        robot.x = new_x
        robot.y = new_y
        robot.heading = new_theta
        robot.linear_velocity = v
        robot.angular_velocity = omega
        omega_l, omega_r = self.kinematics.twist_to_wheel_speeds(v, omega)
        robot.omega_left = omega_l
        robot.omega_right = omega_r

        if (
            self.current_index == len(self.waypoints) - 1
            and math.hypot(tx - robot.x, ty - robot.y) <= self.waypoint_tolerance
        ):
            self._stop_robot(robot)
            self.current_index += 1
            self.state = NavigationState.GOAL_REACHED

        return self.state
