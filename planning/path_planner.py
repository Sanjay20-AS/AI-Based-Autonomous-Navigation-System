"""Unified path-planning interface supporting A* and Dijkstra."""

from mapping.occupancy_grid import OccupancyGrid
from planning._common import PathPlanningResult
from planning.astar import plan_astar
from planning.dijkstra import plan_dijkstra
from planning.heuristics import GridCell

SUPPORTED_ALGORITHMS = ("astar", "dijkstra")
SUPPORTED_MOVEMENT_MODES = ("4dir", "8dir")


class PathPlanner:
    """Common interface for executing A* or Dijkstra on an OccupancyGrid."""

    def __init__(
        self,
        algorithm: str = "astar",
        movement_mode: str = "8dir",
    ) -> None:
        """Initialize the planner with validated algorithm and movement mode."""
        algo = algorithm.strip().lower()
        mode = movement_mode.strip().lower()
        if algo not in SUPPORTED_ALGORITHMS:
            raise ValueError(
                f"Unsupported algorithm '{algorithm}'. "
                f"Expected one of {SUPPORTED_ALGORITHMS}."
            )
        if mode not in SUPPORTED_MOVEMENT_MODES:
            raise ValueError(
                f"Unsupported movement_mode '{movement_mode}'. "
                f"Expected one of {SUPPORTED_MOVEMENT_MODES}."
            )
        self.algorithm = algo
        self.movement_mode = mode

    def plan(
        self,
        occupancy_grid: OccupancyGrid,
        start: GridCell,
        goal: GridCell,
    ) -> PathPlanningResult:
        """Plan a path from start to goal on the given occupancy grid."""
        allow_diagonal = self.movement_mode == "8dir"
        if self.algorithm == "astar":
            return plan_astar(
                occupancy_grid, start, goal, allow_diagonal=allow_diagonal
            )
        return plan_dijkstra(
            occupancy_grid, start, goal, allow_diagonal=allow_diagonal
        )
