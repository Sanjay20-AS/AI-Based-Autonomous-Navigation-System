"""Unit and end-to-end tests for dynamic replanning, no-path, and recovery."""

from config.settings import get_default_settings
from control.path_follower import NavigationState
from simulation.dynamic_obstacle import DynamicObstacle
from simulation.environment import SimulationEnvironment


def test_scenario_a_successful_replanning() -> None:
    """Robot should replan around a moving obstacle and reach the goal."""
    settings = get_default_settings()
    env = SimulationEnvironment(settings)
    dt = 1.0 / settings.fps

    for _ in range(2400):
        env.step(dt)
        if env.path_follower.state == NavigationState.GOAL_REACHED:
            break

    assert env.path_follower.state == NavigationState.GOAL_REACHED


def test_scenario_b_no_available_route_stops_safely() -> None:
    """When dynamic obstacle seals the goal, robot should stop in BLOCKED."""
    settings = get_default_settings()
    # Seal the goal (740, 540) with a stationary dynamic obstacle
    blocker = DynamicObstacle(
        x=710.0,
        y=510.0,
        width=60.0,
        height=60.0,
        vx=0.0,
        vy=0.0,
        min_x=700.0,
        max_x=790.0,
        min_y=500.0,
        max_y=590.0,
    )
    env = SimulationEnvironment(settings, dynamic_obstacles=[blocker])
    assert env.path_follower.state == NavigationState.BLOCKED
    start_pos = env.robot.position
    env.step(1.0 / settings.fps)
    assert env.robot.position == start_pos
    assert env.robot.linear_velocity == 0.0


def test_scenario_c_recovery_when_obstacle_moves_away() -> None:
    """Initially blocked robot should recover and replan once obstacle clears."""
    settings = get_default_settings()
    # Initially blocks goal (740, 540), then moves left out of the way
    moving_blocker = DynamicObstacle(
        x=720.0,
        y=520.0,
        width=40.0,
        height=40.0,
        vx=-60.0,
        vy=0.0,
        min_x=580.0,
        max_x=780.0,
        min_y=510.0,
        max_y=570.0,
    )
    env = SimulationEnvironment(settings, dynamic_obstacles=[moving_blocker])
    assert env.path_follower.state == NavigationState.BLOCKED

    dt = 1.0 / settings.fps
    recovered = False
    for _ in range(300):
        env.step(dt)
        if env.path_follower.state == NavigationState.FOLLOWING:
            recovered = True
            break

    assert recovered is True
    assert env.replan_count >= 1


def test_reset_restores_robot_and_dynamic_obstacles() -> None:
    """Reset should restore robot, dynamic obstacles, and replan count."""
    settings = get_default_settings()
    env = SimulationEnvironment(settings)
    for _ in range(30):
        env.step(1.0 / settings.fps)

    env.reset()
    assert env.robot.position == settings.robot_start
    assert env.replan_count == 0
    assert env.paused is False


def test_clearance_alignment_prevents_immediate_replan_rejection() -> None:
    """A* path with extra_clearance should not be immediately rejected by monitor."""
    settings = get_default_settings()
    env = SimulationEnvironment(settings)
    assert env.occupancy_grid.robot_radius == (
        settings.robot_radius + settings.route_safety_clearance
    )
    check = env.obstacle_monitor.check_route(
        env.robot.x,
        env.robot.y,
        env.path_follower.remaining_waypoints,
        env.dynamic_manager.as_obstacles(),
    )
    assert check.blocked is False


def test_stationary_dynamic_obstacle_has_bounded_replans() -> None:
    """A stationary obstacle near the path should not cause repeated replanning."""
    settings = get_default_settings()
    stationary = DynamicObstacle(
        x=260.0,
        y=140.0,
        width=30.0,
        height=30.0,
        vx=0.0,
        vy=0.0,
        min_x=240.0,
        max_x=320.0,
        min_y=60.0,
        max_y=380.0,
    )
    env = SimulationEnvironment(settings, dynamic_obstacles=[stationary])
    dt = 1.0 / settings.fps
    for _ in range(120):
        env.step(dt)

    # With aligned clearance, initial plan already avoids it -> 0 replans
    assert env.replan_count <= 1


def test_blocked_during_cooldown_stops_robot_safely() -> None:
    """If route becomes blocked while cooldown is active, robot must stop."""
    settings = get_default_settings()
    env = SimulationEnvironment(settings, dynamic_obstacles=[])
    env._replan_cooldown = 1.0  # Active cooldown

    # Place a dynamic obstacle directly on the robot's path
    wx, wy = env.path_follower.remaining_waypoints[1]
    blocker = DynamicObstacle(
        x=wx - 15.0,
        y=wy - 15.0,
        width=30.0,
        height=30.0,
        vx=0.0,
        vy=0.0,
        min_x=0.0,
        max_x=float(settings.window_width),
        min_y=0.0,
        max_y=float(settings.window_height),
    )
    env.dynamic_manager.obstacles = [blocker]
    env.step(1.0 / settings.fps)

    assert env.path_follower.state == NavigationState.BLOCKED
    assert env.robot.linear_velocity == 0.0
    assert env.robot.angular_velocity == 0.0
