"""Unit tests for DynamicObstacle and DynamicObstacleManager."""

import pytest

from simulation.dynamic_obstacle import DynamicObstacle
from simulation.dynamic_obstacle_manager import DynamicObstacleManager
from simulation.obstacles import Obstacle


def test_horizontal_and_vertical_reflection() -> None:
    """DynamicObstacle should reflect off min/max movement bounds."""
    obs = DynamicObstacle(
        x=10.0,
        y=20.0,
        width=20.0,
        height=20.0,
        vx=50.0,
        vy=-40.0,
        min_x=0.0,
        max_x=60.0,
        min_y=0.0,
        max_y=60.0,
    )
    obs.step(1.0)
    assert obs.vx < 0  # Reflected off max_x
    assert obs.vy > 0  # Reflected off min_y
    assert 0.0 <= obs.x <= 40.0
    assert 0.0 <= obs.y <= 40.0


def test_static_obstacle_reflection_and_reset() -> None:
    """DynamicObstacle should not pass through static obstacles and should reset."""
    wall = Obstacle(x=50.0, y=0.0, width=20.0, height=100.0)
    obs = DynamicObstacle(
        x=10.0,
        y=20.0,
        width=20.0,
        height=20.0,
        vx=60.0,
        vy=0.0,
        min_x=0.0,
        max_x=100.0,
        min_y=0.0,
        max_y=100.0,
    )
    obs.step(0.5, static_obstacles=[wall])
    assert obs.x + obs.width <= wall.x
    assert obs.vx < 0

    obs.reset()
    assert (obs.x, obs.y, obs.vx, obs.vy) == (10.0, 20.0, 60.0, 0.0)


def test_invalid_dynamic_obstacle_raises() -> None:
    """Invalid dimensions, bounds, or negative dt should raise ValueError."""
    with pytest.raises(ValueError):
        DynamicObstacle(0, 0, 0, 10, 10, 0, 0, 100, 0, 100)
    with pytest.raises(ValueError):
        DynamicObstacle(95, 0, 10, 10, 10, 0, 0, 100, 0, 100)

    obs = DynamicObstacle(10, 10, 10, 10, 10, 0, 0, 100, 0, 100)
    with pytest.raises(ValueError):
        obs.step(-0.1)


def test_dynamic_obstacle_manager_update_and_reset() -> None:
    """Manager should update, expose Obstacle geometries, and reset."""
    d1 = DynamicObstacle(10, 10, 20, 20, 20, 0, 0, 100, 0, 100)
    mgr = DynamicObstacleManager([d1])
    mgr.update(1.0)
    assert mgr.as_obstacles()[0].x == 30.0
    assert mgr.overlaps_circle(40.0, 20.0, 5.0) is True
    mgr.reset()
    assert mgr.as_obstacles()[0].x == 10.0
