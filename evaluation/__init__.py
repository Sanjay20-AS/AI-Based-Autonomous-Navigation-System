"""Evaluation package for benchmarking, experiments, and reporting."""

from evaluation.benchmark import (
    BenchmarkTrialResult,
    generate_random_occupancy_grid,
    run_planning_benchmark,
)
from evaluation.experiment_runner import (
    NavigationTrialResult,
    run_all_navigation_experiments,
    run_navigation_trial,
)
from evaluation.metrics import (
    SummaryStats,
    compute_grid_path_length,
    compute_travel_distance,
    summarize_values,
)
from evaluation.reporting import (
    export_benchmark_csv,
    export_navigation_csv,
    export_summary_csv,
    generate_charts,
)

__all__ = [
    "BenchmarkTrialResult",
    "NavigationTrialResult",
    "SummaryStats",
    "compute_grid_path_length",
    "compute_travel_distance",
    "export_benchmark_csv",
    "export_navigation_csv",
    "export_summary_csv",
    "generate_charts",
    "generate_random_occupancy_grid",
    "run_all_navigation_experiments",
    "run_navigation_trial",
    "run_planning_benchmark",
    "summarize_values",
]
