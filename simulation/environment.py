"""Main Pygame simulation environment and event loop."""

import pygame

from config.settings import Settings, get_default_settings
from simulation.obstacles import Obstacle, create_default_obstacles
from simulation.robot import Robot
from simulation.visualization import Renderer


class SimulationEnvironment:
    """Manages the 2D simulation state, Pygame window, and main loop."""

    def __init__(self, settings: Settings | None = None) -> None:
        """Initialize simulation state from centralized settings."""
        self.settings: Settings = settings or get_default_settings()
        self.robot: Robot = Robot.from_settings(self.settings)
        self.obstacles: list[Obstacle] = create_default_obstacles(self.settings)
        self.running: bool = False
        self.paused: bool = False

    def toggle_pause(self) -> None:
        """Toggle between paused and running simulation states."""
        self.paused = not self.paused

    def reset(self) -> None:
        """Reset the robot and simulation state to their initial configuration."""
        self.robot.reset()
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

    def step(self) -> None:
        """Advance simulation state by one tick (no-op in Phase 2)."""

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
                for event in pygame.event.get():
                    self.handle_event(event)

                if not self.paused:
                    self.step()

                renderer.render(screen, self.robot, self.obstacles, self.paused)
                pygame.display.flip()
                clock.tick(self.settings.fps)
        finally:
            pygame.quit()
