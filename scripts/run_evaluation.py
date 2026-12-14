"""Entry point for running Phase 7 evaluation benchmarks and experiments."""

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import get_default_settings  # noqa: E402
from evaluation.benchmark import run_planning_benchmark  # noqa: E402
from evaluation.experiment_runner import run_all_navigation_experiments  # noqa: E402
from evaluation.metrics import summarize_values  # noqa: E402
from evaluation.reporting import (  # noqa: E402
    export_benchmark_csv,
    export_navigation_csv,
    export_summary_csv,
    generate_charts,
)


def main() -> int:
    """Run planning benchmarks and navigation experiments, then export outputs."""
    settings = get_default_settings()
    results_dir = PROJECT_ROOT / "results"

    print("Running A* vs Dijkstra planning benchmark (10 deterministic seeds)...")
    benchmark_results = run_planning_benchmark(settings=settings)

    print("Running navigation simulation experiments (4 scenarios)...")
    nav_results = run_all_navigation_experiments(settings=settings)

    export_benchmark_csv(benchmark_results, results_dir / "planning_benchmark.csv")
    export_navigation_csv(nav_results, results_dir / "navigation_trials.csv")
    export_summary_csv(
        benchmark_results,
        results_dir / "evaluation_summary.csv",
        nav_results=nav_results,
    )
    charts = generate_charts(benchmark_results, nav_results, results_dir)

    for algo in ("astar", "dijkstra"):
        subset = [r for r in benchmark_results if r.algorithm == algo]
        t_stats = summarize_values(
            [r.planning_time_ms for r in subset], [r.found for r in subset]
        )
        n_stats = summarize_values([float(r.expanded_nodes) for r in subset])
        print(
            f"  {algo.upper()}: success={t_stats.success_rate * 100:.1f}% | "
            f"mean_time={t_stats.mean:.3f} ms | mean_expanded={n_stats.mean:.1f}"
        )

    for nav in nav_results:
        print(
            f"  Scenario {nav.scenario}: state={nav.final_state} "
            f"success={nav.success} steps={nav.steps} "
            f"dist={nav.travel_distance_px:.1f} px replans={nav.replan_count} "
            f"collisions={nav.collision_count}"
        )

    print(f"Saved CSVs and {len(charts)} charts to {results_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
