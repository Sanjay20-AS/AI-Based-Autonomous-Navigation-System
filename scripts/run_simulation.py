"""Entry point for the AI-Based Autonomous Navigation System."""

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import get_default_settings  # noqa: E402
from simulation.environment import SimulationEnvironment  # noqa: E402


def main() -> int:
    """Validate configuration and launch the 2D Pygame simulation."""
    try:
        settings = get_default_settings()
    except ValueError as exc:
        print(f"Configuration error: {exc}", file=sys.stderr)
        return 1

    env = SimulationEnvironment(settings)
    env.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
