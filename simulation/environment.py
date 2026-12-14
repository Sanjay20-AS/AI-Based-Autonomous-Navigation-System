"""Main Pygame simulation environment and event loop."""

import time

import pygame

from config.settings import Settings, get_default_settings
from simulation.dynamic_obstacle import DynamicObstacle
from simulation.dynamic_obstacle_manager import (
    DynamicObstacleManager,
    create_default_dynamic_obstacles,
)
from simulation.obstacles import Obstacle, create_default_obstacles
from simulation.robot import Robot
from simulation.visualization import Renderer


class SimulationEnvironment:
    """Manages the 2D simulation state, Pygame window, and main loop."""

    def __init__(
        self,
        settings: Settings | None = None,
        dynamic_obstacles: list[DynamicObstacle] | None = None,
    ) -> None:
        """Initialize simulation state, occupancy grid, planner, and follower."""
        self.settings: Settings = settings or get_default_settings()
        self.robot: Robot = Robot.from_settings(self.settings)
        self.obstacles: list[Obstacle] = create_default_obstacles(self.settings)

        dyn_list = (
            create_default_dynamic_obstacles(self.settings)
            if dynamic_obstacles is None
            else dynamic_obstacles
        )
        self.dynamic_manager: DynamicObstacleManager = DynamicObstacleManager(
            dyn_list
        )

        from control.obstacle_monitor import ObstacleMonitor
        from control.path_follower import PathFollower
        from mapping.occupancy_grid import OccupancyGrid
        from planning.path_planner import PathPlanner

        self.occupancy_grid: OccupancyGrid = OccupancyGrid.from_settings(
            self.settings,
            self.obstacles + self.dynamic_manager.as_obstacles(),
            extra_clearance=self.settings.route_safety_clearance,
        )
        self.planner: PathPlanner = PathPlanner(
            algorithm="astar", movement_mode="8dir"
        )
        self.path_follower: PathFollower = PathFollower.from_settings(
            self.settings, self.obstacles
        )
        self.path_follower.set_dynamic_obstacles(
            self.dynamic_manager.as_obstacles()
        )
        self.obstacle_monitor: ObstacleMonitor = ObstacleMonitor.from_settings(
            self.settings
        )

        self.running: bool = False
        self.paused: bool = False
        self.replan_count: int = 0
        self.replanning_time_seconds: float = 0.0
        self._replan_cooldown: float = 0.0
        self._plan_initial_path()

    def _plan_initial_path(self) -> None:
        """Plan a path from the robot's initial position to the configured goal."""
        self.occupancy_grid.build(
            self.obstacles + self.dynamic_manager.as_obstacles()
        )
        start_cell = self.occupancy_grid.transform.world_to_grid(
            *self.robot.position
        )
        goal_cell = self.occupancy_grid.transform.world_to_grid(
            *self.settings.goal_position
        )
        if self.occupancy_grid.is_occupied(
            *start_cell
        ) or self.occupancy_grid.is_occupied(*goal_cell):
            self.path_follower.set_path([])
            return

        result = self.planner.plan(self.occupancy_grid, start_cell, goal_cell)
        if result.found:
            self.path_follower.set_path(
                result.path, goal_position=self.settings.goal_position
            )
        else:
            self.path_follower.set_path([])

    def _replan(self) -> bool:
        """Rebuild occupancy grid and replan from current robot position."""
        t0 = time.perf_counter()
        try:
            self._replan_cooldown = self.settings.replan_cooldown_seconds
            self.occupancy_grid.build(
                self.obstacles + self.dynamic_manager.as_obstacles()
            )
            start_cell = self.occupancy_grid.transform.world_to_grid(
                *self.robot.position
            )
            goal_cell = self.occupancy_grid.transform.world_to_grid(
                *self.settings.goal_position
            )

            if self.occupancy_grid.is_occupied(
                *start_cell
            ) or self.occupancy_grid.is_occupied(*goal_cell):
                self.path_follower.set_path([])
                return False

            result = self.planner.plan(
                self.occupancy_grid, start_cell, goal_cell
            )
            if result.found:
                self.path_follower.set_path(
                    result.path, goal_position=self.settings.goal_position
                )
                self.replan_count += 1
                return True

            self.path_follower.set_path([])
            return False
        finally:
            self.replanning_time_seconds += time.perf_counter() - t0

    def toggle_pause(self) -> None:
        """Toggle between paused and running simulation states."""
        self.paused = not self.paused

    def reset(self) -> None:
        """Reset robot, dynamic obstacles, occupancy grid, and navigation state."""
        self.robot.reset()
        self.dynamic_manager.reset()
        self.path_follower.set_dynamic_obstacles(
            self.dynamic_manager.as_obstacles()
        )
        self.replan_count = 0
        self.replanning_time_seconds = 0.0
        self._replan_cooldown = 0.0
        self._plan_initial_path()
        self.paused = False

    def handle_event(self, event: pygame.event.Event) -> None:
        """Process a single Pygame event."""
        if event.type == pygame.QUIT:
            self.running = False
        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_SPACE:
                self.toggle_pause()
            elif event.key == pygame.K_r:
                self.reset()

    def step(self, dt: float = 0.0) -> None:
        """Advance dynamic obstacles, monitor route, replan, and move robot.

        Note: Robot collision checks are performed against post-step dynamic
        obstacle positions (reactive substepped safety, not 4D space-time).
        """
        if dt <= 0.0:
            return

        from control.path_follower import NavigationState

        self.dynamic_manager.update(dt, static_obstacles=self.obstacles)
        dyn_obs = self.dynamic_manager.as_obstacles()
        self.path_follower.set_dynamic_obstacles(dyn_obs)
        self._replan_cooldown = max(0.0, self._replan_cooldown - dt)

        if self.path_follower.state == NavigationState.FOLLOWING:
            check = self.obstacle_monitor.check_route(
                self.robot.x,
                self.robot.y,
                self.path_follower.remaining_waypoints,
                dyn_obs,
            )
            if check.blocked:
                self.robot.linear_velocity = 0.0
                self.robot.angular_velocity = 0.0
                self.robot.omega_left = 0.0
                self.robot.omega_right = 0.0
                if self._replan_cooldown <= 0.0:
                    self._replan()
                else:
                    self.path_follower.state = NavigationState.BLOCKED
        elif (
            self.path_follower.state == NavigationState.BLOCKED
            and self._replan_cooldown <= 0.0
        ):
            self._replan()

        if self.path_follower.state == NavigationState.FOLLOWING:
            self.path_follower.update(self.robot, dt)

    def run(self) -> None:
        """Open the Pygame window and run the main simulation loop."""
        pygame.init()
        try:
            screen = pygame.display.set_mode(
                (self.settings.window_width, self.settings.window_height)
            )
            pygame.display.set_caption(self.settings.app_name)
            clock = pygame.time.Clock()
            renderer = Renderer(self.settings)
            self.running = True

            while self.running:
                dt = clock.tick(self.settings.fps) / 1000.0
                for event in pygame.event.get():
                    self.handle_event(event)

                if not self.paused:
                    self.step(dt)

                renderer.render(
                    screen,
                    self.robot,
                    self.obstacles,
                    self.paused,
                    waypoints=self.path_follower.remaining_waypoints,
                    nav_state=self.path_follower.state.value,
                    dynamic_obstacles=self.dynamic_manager.as_obstacles(),
                    replan_count=self.replan_count,
                )
                pygame.display.flip()
        finally:
            pygame.quit()
