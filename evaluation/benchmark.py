"""Deterministic A* vs Dijkstra planning benchmark on identical grids."""

import random
from dataclasses import dataclass

from config.settings import Settings, get_default_settings
from evaluation.metrics import compute_grid_path_length
from mapping.occupancy_grid import OccupancyGrid
from planning.heuristics import GridCell
from planning.path_planner import PathPlanner
from simulation.obstacles import Obstacle


@dataclass(frozen=True)
class BenchmarkTrialResult:
    """Measured planning metrics for one algorithm on one deterministic map."""

    trial_id: int
    seed: int
    algorithm: str
    movement_mode: str
    found: bool
    path_length_cells: float
    path_cost: float
    expanded_nodes: int
    planning_time_ms: float


def generate_random_occupancy_grid(
    settings: Settings,
    seed: int,
    obstacle_count: int = 8,
) -> tuple[OccupancyGrid, GridCell, GridCell]:
    """Generate a deterministic OccupancyGrid with free start and goal cells."""
    rng = random.Random(seed)
    rx, ry = settings.robot_start
    gx, gy = settings.goal_position
    clearance = settings.robot_radius * 2.0

    obstacles: list[Obstacle] = []
    attempts = 0
    while len(obstacles) < obstacle_count and attempts < obstacle_count * 10:
        attempts += 1
        w = float(rng.randint(30, 80))
        h = float(rng.randint(30, 120))
        x = float(rng.randint(20, max(20, int(settings.window_width - w - 20))))
        y = float(rng.randint(20, max(20, int(settings.window_height - h - 20))))
        obs = Obstacle(x=x, y=y, width=w, height=h)
        if obs.contains_circle(rx, ry, clearance) or obs.contains_circle(
            gx, gy, clearance
        ):
            continue
        obstacles.append(obs)

    grid = OccupancyGrid.from_settings(settings, obstacles=obstacles)
    start_cell = grid.transform.world_to_grid(rx, ry)
    goal_cell = grid.transform.world_to_grid(gx, gy)
    return grid, start_cell, goal_cell


def run_planning_benchmark(
    settings: Settings | None = None,
    seeds: list[int] | None = None,
    movement_mode: str = "8dir",
) -> list[BenchmarkTrialResult]:
    """Run A* and Dijkstra on identical deterministic occupancy grids."""
    cfg = settings or get_default_settings()
    trial_seeds = seeds if seeds is not None else list(range(100, 110))
    results: list[BenchmarkTrialResult] = []

    planners = (
        PathPlanner(algorithm="astar", movement_mode=movement_mode),
        PathPlanner(algorithm="dijkstra", movement_mode=movement_mode),
    )

    for idx, seed in enumerate(trial_seeds):
        grid, start_cell, goal_cell = generate_random_occupancy_grid(cfg, seed)
        for planner in planners:
            res = planner.plan(grid, start_cell, goal_cell)
            results.append(
                BenchmarkTrialResult(
                    trial_id=idx,
                    seed=seed,
                    algorithm=res.algorithm,
                    movement_mode=res.movement_mode,
                    found=res.found,
                    path_length_cells=compute_grid_path_length(res.path),
                    path_cost=res.cost,
                    expanded_nodes=res.expanded_nodes,
                    planning_time_ms=res.duration_seconds * 1000.0,
                )
            )

    return results
