"""Unit tests for centralized configuration and validation."""

import pytest

from config.settings import Settings, get_default_settings


def test_default_settings_valid() -> None:
    """Default settings should instantiate and pass validation."""
    settings = get_default_settings()
    assert settings.app_name == "AI-Based Autonomous Navigation System"
    assert settings.window_width == 800
    assert settings.window_height == 600
    assert settings.grid_rows == 30
    assert settings.grid_cols == 40
    assert settings.cell_size == 20
    assert settings.fps == 60
    assert settings.robot_speed > 0
    assert settings.robot_radius > 0
    assert "robot" in settings.colors


@pytest.mark.parametrize(
    ("width", "height"),
    [
        (0, 600),
        (-100, 600),
        (800, 0),
        (800, -50),
    ],
)
def test_invalid_window_dimensions(width: int, height: int) -> None:
    """Non-positive window dimensions should raise ValueError."""
    with pytest.raises(ValueError, match="Window dimensions"):
        Settings(window_width=width, window_height=height)


@pytest.mark.parametrize(
    ("rows", "cols", "cell_size"),
    [
        (0, 40, 20),
        (30, -1, 20),
        (30, 40, 0),
        (30, 40, -10),
    ],
)
def test_invalid_grid_dimensions(rows: int, cols: int, cell_size: int) -> None:
    """Non-positive grid dimensions or cell size should raise ValueError."""
    with pytest.raises(ValueError):
        Settings(grid_rows=rows, grid_cols=cols, cell_size=cell_size)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"robot_speed": 0.0},
        {"robot_speed": -15.0},
        {"robot_radius": 0.0},
        {"robot_radius": -5.0},
        {"robot_start": (-1.0, 50.0)},
        {"robot_start": (850.0, 50.0)},
        {"goal_position": (50.0, -10.0)},
        {"goal_position": (50.0, 650.0)},
    ],
)
def test_invalid_robot_configuration(kwargs: dict[str, object]) -> None:
    """Invalid speed, radius, or out-of-bounds positions should raise ValueError."""
    with pytest.raises(ValueError):
        Settings(**kwargs)  # type: ignore[arg-type]
