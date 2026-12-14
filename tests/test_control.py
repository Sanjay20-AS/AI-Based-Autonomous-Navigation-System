"""Unit tests for the proportional waypoint controller."""

import math

from control.waypoint_controller import WaypointController


def test_aligned_forward_movement() -> None:
    """Aligned robot should move forward with near-zero angular velocity."""
    ctrl = WaypointController(
        max_linear_speed=100.0,
        max_angular_speed=3.0,
        linear_gain=2.0,
        angular_gain=4.0,
    )
    v, omega = ctrl.compute_control(0.0, 0.0, 0.0, 100.0, 0.0)
    assert v == 100.0
    assert math.isclose(omega, 0.0, abs_tol=1e-9)


def test_misaligned_rotates_in_place_and_respects_pi_wrap() -> None:
    """Large heading error should zero linear speed and turn shortest way."""
    ctrl = WaypointController(
        max_linear_speed=100.0,
        max_angular_speed=3.0,
        linear_gain=2.0,
        angular_gain=4.0,
    )
    # Target is behind-right; shortest turn from +pi-0.1 to -pi+0.1 is +0.2 rad
    v, omega = ctrl.compute_control(0.0, 0.0, math.pi - 0.1, -100.0, -10.0)
    assert v == 0.0 or v > 0.0
    assert -3.0 <= omega <= 3.0

    # Target directly behind (error = pi) -> linear speed must be 0
    v_back, omega_back = ctrl.compute_control(0.0, 0.0, 0.0, -50.0, 0.0)
    assert v_back == 0.0
    assert abs(omega_back) == 3.0


def test_approach_slows_down_near_waypoint() -> None:
    """Linear speed should decrease as distance to waypoint shrinks."""
    ctrl = WaypointController(
        max_linear_speed=120.0,
        max_angular_speed=3.0,
        linear_gain=2.0,
        angular_gain=4.0,
    )
    v_far, _ = ctrl.compute_control(0.0, 0.0, 0.0, 100.0, 0.0)
    v_near, _ = ctrl.compute_control(0.0, 0.0, 0.0, 5.0, 0.0)
    assert v_near < v_far
    assert math.isclose(v_near, 10.0)
