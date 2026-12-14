"""Pygame rendering utilities for the 2D simulation environment."""

import math

import pygame

from config.settings import Settings
from simulation.obstacles import Obstacle
from simulation.robot import Robot


class Renderer:
    """Handles all 2D Pygame drawing operations for the simulation."""

    def __init__(self, settings: Settings) -> None:
        """Initialize renderer with centralized settings and cached font."""
        self.settings = settings
        self._font = pygame.font.SysFont(None, 24)

    def render(
        self,
        surface: pygame.Surface,
        robot: Robot,
        obstacles: list[Obstacle],
        paused: bool,
        waypoints: list[tuple[float, float]] | None = None,
        nav_state: str | None = None,
        dynamic_obstacles: list[Obstacle] | None = None,
        replan_count: int = 0,
    ) -> None:
        """Draw the complete simulation frame onto the target surface."""
        self._draw_background(surface)
        self._draw_grid(surface)
        self._draw_obstacles(surface, obstacles)
        if dynamic_obstacles:
            self._draw_dynamic_obstacles(surface, dynamic_obstacles)
        if waypoints:
            self._draw_path(surface, robot, waypoints)
        self._draw_start_marker(surface)
        self._draw_goal(surface)
        self._draw_robot(surface, robot)
        self._draw_status(surface, paused, nav_state, replan_count)

    def _draw_background(self, surface: pygame.Surface) -> None:
        """Fill the background with the configured color."""
        bg_color = self.settings.colors.get("background", (245, 245, 245))
        surface.fill(bg_color)

    def _draw_grid(self, surface: pygame.Surface) -> None:
        """Draw the 2D coordinate grid."""
        grid_color = self.settings.colors.get("grid_line", (210, 210, 210))
        width = self.settings.window_width
        height = self.settings.window_height
        cell = self.settings.cell_size

        for x in range(0, width + 1, cell):
            pygame.draw.line(surface, grid_color, (x, 0), (x, height), 1)
        for y in range(0, height + 1, cell):
            pygame.draw.line(surface, grid_color, (0, y), (width, y), 1)

    def _draw_obstacles(
        self, surface: pygame.Surface, obstacles: list[Obstacle]
    ) -> None:
        """Draw all static rectangular obstacles."""
        obs_color = self.settings.colors.get("obstacle", (40, 40, 40))
        for obs in obstacles:
            rect = pygame.Rect(
                int(obs.x), int(obs.y), int(obs.width), int(obs.height)
            )
            pygame.draw.rect(surface, obs_color, rect)

    def _draw_dynamic_obstacles(
        self, surface: pygame.Surface, obstacles: list[Obstacle]
    ) -> None:
        """Draw all moving rectangular obstacles."""
        dyn_color = self.settings.colors.get(
            "dynamic_obstacle", (200, 60, 60)
        )
        for obs in obstacles:
            rect = pygame.Rect(
                int(obs.x), int(obs.y), int(obs.width), int(obs.height)
            )
            pygame.draw.rect(surface, dyn_color, rect)

    def _draw_start_marker(self, surface: pygame.Surface) -> None:
        """Draw a subtle ring marking the robot's starting position."""
        sx, sy = self.settings.robot_start
        start_color = (120, 160, 220)
        pygame.draw.circle(
            surface,
            start_color,
            (int(sx), int(sy)),
            int(self.settings.robot_radius) + 4,
            2,
        )

    def _draw_goal(self, surface: pygame.Surface) -> None:
        """Draw the target goal position."""
        gx, gy = self.settings.goal_position
        goal_color = self.settings.colors.get("goal", (40, 180, 90))
        center = (int(gx), int(gy))
        pygame.draw.circle(surface, goal_color, center, 10)
        pygame.draw.circle(surface, (20, 100, 45), center, 14, 2)

    def _draw_robot(self, surface: pygame.Surface, robot: Robot) -> None:
        """Draw the circular robot body and its forward orientation indicator."""
        center = (int(robot.x), int(robot.y))
        radius = int(robot.radius)
        pygame.draw.circle(surface, robot.color, center, radius)
        pygame.draw.circle(surface, (15, 60, 120), center, radius, 2)

        end_x = robot.x + math.cos(robot.heading) * robot.radius
        end_y = robot.y + math.sin(robot.heading) * robot.radius
        pygame.draw.line(
            surface,
            (255, 255, 255),
            center,
            (int(end_x), int(end_y)),
            2,
        )

    def _draw_path(
        self,
        surface: pygame.Surface,
        robot: Robot,
        waypoints: list[tuple[float, float]],
    ) -> None:
        """Draw the remaining planned waypoint path."""
        path_color = self.settings.colors.get("path", (230, 140, 30))
        points = [(int(robot.x), int(robot.y))] + [
            (int(wx), int(wy)) for wx, wy in waypoints
        ]
        if len(points) >= 2:
            pygame.draw.lines(surface, path_color, False, points, 2)

    def _draw_status(
        self,
        surface: pygame.Surface,
        paused: bool,
        nav_state: str | None = None,
        replan_count: int = 0,
    ) -> None:
        """Draw a simple RUNNING / PAUSED and navigation status indicator."""
        state_suffix = f" | Nav: {nav_state}" if nav_state else ""
        replan_suffix = f" | Replans: {replan_count}" if replan_count > 0 else ""
        label = (
            f"PAUSED{state_suffix}{replan_suffix} (SPACE: Resume | R: Reset)"
            if paused
            else f"RUNNING{state_suffix}{replan_suffix} (SPACE: Pause | R: Reset)"
        )
        color = (180, 50, 50) if paused else (40, 120, 60)
        text_surface = self._font.render(label, True, color)
        surface.blit(text_surface, (10, 10))
