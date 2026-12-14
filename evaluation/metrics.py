"""Reusable navigation metrics and statistical summary helpers."""

import math
import statistics
from dataclasses import dataclass

from planning.heuristics import GridCell


@dataclass(frozen=True)
class SummaryStats:
    """Aggregate statistics across a collection of numeric measurements.

    Note: std_dev uses population standard deviation (pstdev, ddof=0).
    """

    count: int
    mean: float
    median: float
    std_dev: float
    minimum: float
    maximum: float
    success_rate: float


def compute_grid_path_length(path: list[GridCell]) -> float:
    """Compute Euclidean length of a grid path in cell units."""
    if len(path) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(path)):
        dr = path[i][0] - path[i - 1][0]
        dc = path[i][1] - path[i - 1][1]
        total += math.hypot(dr, dc)
    return total


def compute_travel_distance(positions: list[tuple[float, float]]) -> float:
    """Compute total Euclidean travel distance in pixels from (x, y) trace."""
    if len(positions) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(positions)):
        dx = positions[i][0] - positions[i - 1][0]
        dy = positions[i][1] - positions[i - 1][1]
        total += math.hypot(dx, dy)
    return total


def summarize_values(
    values: list[float],
    successes: list[bool] | None = None,
) -> SummaryStats:
    """Compute mean, median, population std_dev, min, max, and success rate."""
    if not values:
        return SummaryStats(
            count=0,
            mean=0.0,
            median=0.0,
            std_dev=0.0,
            minimum=0.0,
            maximum=0.0,
            success_rate=0.0,
        )

    count = len(values)
    mean_val = statistics.fmean(values)
    median_val = statistics.median(values)
    std_val = statistics.pstdev(values) if count > 1 else 0.0
    min_val = min(values)
    max_val = max(values)

    if successes is None or not successes:
        rate = 0.0
    else:
        rate = sum(1 for s in successes if s) / len(successes)

    return SummaryStats(
        count=count,
        mean=mean_val,
        median=median_val,
        std_dev=std_val,
        minimum=min_val,
        maximum=max_val,
        success_rate=rate,
    )
