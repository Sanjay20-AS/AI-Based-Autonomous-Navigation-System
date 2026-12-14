"""Entry point for the AI-Based Autonomous Navigation System."""

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import get_default_settings  # noqa: E402


def main() -> int:
    """Initialize and validate project configuration, then exit cleanly."""
    try:
        settings = get_default_settings()
    except ValueError as exc:
        print(f"Configuration error: {exc}", file=sys.stderr)
        return 1

    print(f"Initialized {settings.app_name}")
    print(
        f"Window: {settings.window_width}x{settings.window_height} "
        f"@ {settings.fps} FPS | "
        f"Grid: {settings.grid_rows}x{settings.grid_cols} "
        f"(cell={settings.cell_size}px)"
    )
    print(
        f"Robot start: {settings.robot_start} | Goal: {settings.goal_position} | "
        f"Speed: {settings.robot_speed} px/s | Radius: {settings.robot_radius} px"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
