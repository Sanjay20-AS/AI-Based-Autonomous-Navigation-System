"""Unit tests for path following, swept collision safety, and end-to-end nav."""

import math

from config.settings import get_default_settings
from control.path_follower import NavigationState, PathFollower
from simulation.environment import SimulationEnvironment
from simulation.obstacles import Obstacle
from simulation.robot import Robot


def test_empty_path_sets_blocked_state() -> None:
    """Setting an empty path should place PathFollower in BLOCKED state."""
    settings = get_default_settings()
    follower = PathFollower.from_settings(settings, [])
    follower.set_path([])
    assert follower.state == NavigationState.BLOCKED
    assert follower.waypoints == []


def test_end_to_end_navigation_reaches_goal_without_collision() -> None:
    """Robot should autonomously follow A* path to goal without collisions."""
    settings = get_default_settings()
    env = SimulationEnvironment(settings)
    assert env.path_follower.state == NavigationState.FOLLOWING

    dt = 1.0 / settings.fps
    max_steps = 2000  # ~33 seconds max
    for _ in range(max_steps):
        env.step(dt)
        if env.path_follower.state in (
            NavigationState.GOAL_REACHED,
            NavigationState.BLOCKED,
        ):
            break

    assert env.path_follower.state == NavigationState.GOAL_REACHED
    gx, gy = settings.goal_position
    dist = math.hypot(gx - env.robot.x, gy - env.robot.y)
    assert dist <= settings.waypoint_tolerance + 1e-6
    assert env.robot.linear_velocity == 0.0
    assert env.robot.angular_velocity == 0.0


def test_swept_collision_prevents_tunneling_and_blocks() -> None:
    """Large dt step toward an obstacle should be caught by swept collision."""
    settings = get_default_settings()
    wall = Obstacle(x=100.0, y=0.0, width=20.0, height=200.0)
    follower = PathFollower.from_settings(settings, [wall])
    robot = Robot(
        x=80.0,
        y=100.0,
        radius=10.0,
        heading=0.0,
        initial_x=80.0,
        initial_y=100.0,
    )
    follower.waypoints = [(200.0, 100.0)]
    follower.current_index = 0
    follower.state = NavigationState.FOLLOWING

    # Large dt=1.0s would jump 120px past x=100..120 wall without swept check
    state = follower.update(robot, dt=1.0)
    assert state == NavigationState.BLOCKED
    assert robot.position == (80.0, 100.0)
    assert robot.linear_velocity == 0.0


def test_boundary_safety_blocks_out_of_bounds_motion() -> None:
    """Robot should not move outside simulation boundaries."""
    settings = get_default_settings()
    follower = PathFollower.from_settings(settings, [])
    robot = Robot(
        x=12.0,
        y=100.0,
        radius=10.0,
        heading=math.pi,
        initial_x=12.0,
        initial_y=100.0,
    )
    follower.waypoints = [(0.0, 100.0)]
    follower.current_index = 0
    follower.state = NavigationState.FOLLOWING

    state = follower.update(robot, dt=0.5)
    assert state == NavigationState.BLOCKED
    assert robot.x >= robot.radius
