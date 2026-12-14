"""Main Pygame simulation environment and event loop."""

import pygame

from config.settings import Settings, get_default_settings
from simulation.obstacles import Obstacle, create_default_obstacles
from simulation.robot import Robot
from simulation.visualization import Renderer


class SimulationEnvironment:
    """Manages the 2D simulation state, Pygame window, and main loop."""

    def __init__(self, settings: Settings | None = None) -> None:
        """Initialize simulation state, occupancy grid, planner, and follower."""
        self.settings: Settings = settings or get_default_settings()
        self.robot: Robot = Robot.from_settings(self.settings)
        self.obstacles: list[Obstacle] = create_default_obstacles(self.settings)
        from control.path_follower import PathFollower
        from mapping.occupancy_grid import OccupancyGrid
        from planning.path_planner import PathPlanner

        self.occupancy_grid: OccupancyGrid = OccupancyGrid.from_settings(
            self.settings, self.obstacles
        )
        self.planner: PathPlanner = PathPlanner(
            algorithm="astar", movement_mode="8dir"
        )
        self.path_follower: PathFollower = PathFollower.from_settings(
            self.settings, self.obstacles
        )
        self.running: bool = False
        self.paused: bool = False
        self._plan_initial_path()

    def _plan_initial_path(self) -> None:
        """Plan a path from the robot's initial position to the configured goal."""
        start_cell = self.occupancy_grid.transform.world_to_grid(
            *self.robot.position
        )
        goal_cell = self.occupancy_grid.transform.world_to_grid(
            *self.settings.goal_position
        )
        result = self.planner.plan(self.occupancy_grid, start_cell, goal_cell)
        if result.found:
            self.path_follower.set_path(
                result.path, goal_position=self.settings.goal_position
            )
        else:
            self.path_follower.set_path([])

    def toggle_pause(self) -> None:
        """Toggle between paused and running simulation states."""
        self.paused = not self.paused

    def reset(self) -> None:
        """Reset the robot, path follower, and simulation state."""
        self.robot.reset()
        self.path_follower.reset()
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
        """Advance autonomous robot movement by elapsed time dt (seconds)."""
        if dt > 0.0:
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
                )
                pygame.display.flip()
        finally:
            pygame.quit()
