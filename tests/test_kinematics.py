"""Unit tests for differential-drive kinematics."""

import math

import pytest

from simulation.kinematics import DifferentialDriveKinematics, normalize_angle


def test_straight_line_movement() -> None:
    """Equal wheel speeds should produce straight-line motion."""
    kin = DifferentialDriveKinematics(wheel_radius=5.0, wheel_separation=20.0)
    v, omega = kin.wheel_speeds_to_twist(4.0, 4.0)
    assert math.isclose(v, 20.0)
    assert math.isclose(omega, 0.0)

    x, y, theta = kin.integrate_pose(10.0, 20.0, 0.0, v, omega, dt=2.0)
    assert math.isclose(x, 50.0)
    assert math.isclose(y, 20.0, abs_tol=1e-9)
    assert math.isclose(theta, 0.0, abs_tol=1e-9)


def test_rotation_in_place() -> None:
    """Opposite wheel speeds should rotate in place without translation."""
    kin = DifferentialDriveKinematics(wheel_radius=5.0, wheel_separation=20.0)
    v, omega = kin.wheel_speeds_to_twist(-2.0, 2.0)
    assert math.isclose(v, 0.0)
    assert math.isclose(omega, 1.0)

    x, y, theta = kin.integrate_pose(50.0, 50.0, 0.0, v, omega, dt=math.pi / 2.0)
    assert math.isclose(x, 50.0, abs_tol=1e-9)
    assert math.isclose(y, 50.0, abs_tol=1e-9)
    assert math.isclose(theta, math.pi / 2.0, abs_tol=1e-9)


def test_curved_movement_and_frame_rate_independence() -> None:
    """Exact arc integration should be independent of step size dt."""
    kin = DifferentialDriveKinematics(wheel_radius=5.0, wheel_separation=20.0)
    x1, y1, th1 = kin.integrate_pose(0.0, 0.0, 0.0, 40.0, 0.5, dt=1.0)

    x2, y2, th2 = 0.0, 0.0, 0.0
    for _ in range(10):
        x2, y2, th2 = kin.integrate_pose(x2, y2, th2, 40.0, 0.5, dt=0.1)

    assert math.isclose(x1, x2, abs_tol=1e-9)
    assert math.isclose(y1, y2, abs_tol=1e-9)
    assert math.isclose(th1, th2, abs_tol=1e-9)


def test_small_angular_velocity_and_zero_dt() -> None:
    """Near-zero omega should use straight-line branch; dt=0 should be no-op."""
    kin = DifferentialDriveKinematics(wheel_radius=5.0, wheel_separation=20.0)
    x, y, theta = kin.integrate_pose(0.0, 0.0, 0.0, 10.0, 1e-8, dt=1.0)
    assert math.isclose(x, 10.0, abs_tol=1e-6)
    assert math.isclose(y, 0.0, abs_tol=1e-6)

    x0, y0, th0 = kin.integrate_pose(5.0, 6.0, 0.5, 10.0, 1.0, dt=0.0)
    assert (x0, y0, th0) == (5.0, 6.0, 0.5)


def test_invalid_kinematics_parameters() -> None:
    """Non-positive wheel parameters or negative dt should raise ValueError."""
    with pytest.raises(ValueError):
        DifferentialDriveKinematics(wheel_radius=0.0, wheel_separation=20.0)
    with pytest.raises(ValueError):
        DifferentialDriveKinematics(wheel_radius=5.0, wheel_separation=-1.0)

    kin = DifferentialDriveKinematics(wheel_radius=5.0, wheel_separation=20.0)
    with pytest.raises(ValueError):
        kin.integrate_pose(0.0, 0.0, 0.0, 10.0, 0.0, dt=-0.1)


def test_normalize_angle() -> None:
    """Angles should normalize into [-pi, pi)."""
    assert math.isclose(normalize_angle(3 * math.pi), -math.pi, abs_tol=1e-9)
    assert math.isclose(normalize_angle(-3 * math.pi / 2), math.pi / 2, abs_tol=1e-9)
