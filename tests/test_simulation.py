"""Unit tests for the Phase 2 2D simulation components."""

import os

import pygame

from config.settings import get_default_settings
from simulation.environment import SimulationEnvironment
from simulation.obstacles import Obstacle, create_default_obstacles
from simulation.robot import Robot
from simulation.visualization import Renderer


def test_robot_initialization_from_settings() -> None:
    """Robot should initialize with configured start position, radius, and color."""
    settings = get_default_settings()
    robot = Robot.from_settings(settings)

    assert robot.position == settings.robot_start
    assert robot.radius == settings.robot_radius
    assert robot.heading == 0.0
    assert robot.color == settings.colors["robot"]


def test_robot_reset_restores_initial_state() -> None:
    """Resetting the robot should restore its initial position and heading."""
    settings = get_default_settings()
    robot = Robot.from_settings(settings, heading=0.5)

    robot.x = 250.0
    robot.y = 300.0
    robot.heading = 1.5
    robot.reset()

    assert robot.position == settings.robot_start
    assert robot.heading == 0.5


def test_obstacles_within_bounds_and_clear_of_start_and_goal() -> None:
    """Default obstacles must stay within window bounds and not overlap start/goal."""
    settings = get_default_settings()
    obstacles = create_default_obstacles(settings)

    assert len(obstacles) > 0
    rx, ry = settings.robot_start
    gx, gy = settings.goal_position

    for obs in obstacles:
        assert isinstance(obs, Obstacle)
        assert obs.is_within_bounds(settings.window_width, settings.window_height)
        assert not obs.contains_circle(rx, ry, settings.robot_radius)
        assert not obs.contains_circle(gx, gy, settings.robot_radius)


def test_simulation_pause_resume_and_reset() -> None:
    """Environment should toggle pause/resume and reset robot and paused state."""
    settings = get_default_settings()
    env = SimulationEnvironment(settings)

    assert env.paused is False
    env.toggle_pause()
    assert env.paused is True

    env.robot.x = 400.0
    env.reset()
    assert env.paused is False
    assert env.robot.position == settings.robot_start


def test_simulation_event_handling() -> None:
    """SPACE, R, and QUIT events should update environment state."""
    env = SimulationEnvironment()
    env.running = True

    env.handle_event(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_SPACE))
    assert env.paused is True

    env.robot.x = 300.0
    env.handle_event(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
    assert env.paused is False
    assert env.robot.position == env.settings.robot_start

    env.handle_event(pygame.event.Event(pygame.QUIT))
    assert env.running is False


def test_renderer_headless_draw() -> None:
    """Renderer should draw a frame onto an offscreen surface without a display."""
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    pygame.init()
    try:
        settings = get_default_settings()
        surface = pygame.Surface((settings.window_width, settings.window_height))
        renderer = Renderer(settings)
        robot = Robot.from_settings(settings)
        obstacles = create_default_obstacles(settings)

        renderer.render(surface, robot, obstacles, paused=False)
        renderer.render(surface, robot, obstacles, paused=True)
    finally:
        pygame.quit()
