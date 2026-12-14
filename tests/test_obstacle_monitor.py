"""Unit tests for ObstacleMonitor route blockage detection."""

from control.obstacle_monitor import ObstacleMonitor
from simulation.obstacles import Obstacle


def test_clear_route_and_unrelated_obstacle() -> None:
    """Far-away dynamic obstacles should not flag the route as blocked."""
    monitor = ObstacleMonitor(robot_radius=10.0, safety_clearance=4.0)
    far_obs = [Obstacle(x=400.0, y=400.0, width=20.0, height=20.0)]
    res = monitor.check_route(0.0, 0.0, [(100.0, 0.0), (200.0, 0.0)], far_obs)
    assert res.blocked is False


def test_obstacle_blocking_segment_detected() -> None:
    """Obstacle intersecting a remaining route segment should trigger blockage."""
    monitor = ObstacleMonitor(robot_radius=10.0, safety_clearance=4.0)
    blocking_obs = [Obstacle(x=90.0, y=-10.0, width=20.0, height=30.0)]
    res = monitor.check_route(0.0, 0.0, [(200.0, 0.0)], blocking_obs)
    assert res.blocked is True
