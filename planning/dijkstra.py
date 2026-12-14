"""Dijkstra grid pathfinding algorithm."""

import heapq
import time

from mapping.occupancy_grid import OccupancyGrid
from planning._common import (
    PathPlanningResult,
    iter_neighbors,
    reconstruct_path,
    validate_grid_and_endpoints,
)
from planning.heuristics import GridCell


def plan_dijkstra(
    occupancy_grid: OccupancyGrid,
    start: GridCell,
    goal: GridCell,
    allow_diagonal: bool = True,
) -> PathPlanningResult:
    """Find an optimal collision-free path from start to goal using Dijkstra.

    Args:
        occupancy_grid: OccupancyGrid representing free (0) and occupied (1) cells.
        start: Starting (row, col) grid cell.
        goal: Target (row, col) grid cell.
        allow_diagonal: If True, use 8-directional movement; otherwise 4-directional.

    Returns:
        PathPlanningResult containing the path, cost, and search metrics.
    """
    t0 = time.perf_counter()
    grid = validate_grid_and_endpoints(occupancy_grid, start, goal)
    mode = "8dir" if allow_diagonal else "4dir"

    if start == goal:
        return PathPlanningResult(
            found=True,
            path=[start],
            cost=0.0,
            expanded_nodes=0,
            duration_seconds=time.perf_counter() - t0,
            algorithm="dijkstra",
            movement_mode=mode,
        )

    dist: dict[GridCell, float] = {start: 0.0}
    came_from: dict[GridCell, GridCell] = {}
    open_heap: list[tuple[float, GridCell]] = [(0.0, start)]
    expanded_nodes = 0

    while open_heap:
        current_dist, current = heapq.heappop(open_heap)
        if current_dist > dist[current] + 1e-12:
            continue

        expanded_nodes += 1
        if current == goal:
            path = reconstruct_path(came_from, start, goal)
            return PathPlanningResult(
                found=True,
                path=path,
                cost=current_dist,
                expanded_nodes=expanded_nodes,
                duration_seconds=time.perf_counter() - t0,
                algorithm="dijkstra",
                movement_mode=mode,
            )

        for neighbor, step_cost in iter_neighbors(grid, current, allow_diagonal):
            tentative_dist = current_dist + step_cost
            if tentative_dist < dist.get(neighbor, float("inf")):
                dist[neighbor] = tentative_dist
                came_from[neighbor] = current
                heapq.heappush(open_heap, (tentative_dist, neighbor))

    return PathPlanningResult(
        found=False,
        path=[],
        cost=0.0,
        expanded_nodes=expanded_nodes,
        duration_seconds=time.perf_counter() - t0,
        algorithm="dijkstra",
        movement_mode=mode,
    )
