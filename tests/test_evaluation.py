"""Unit tests for Phase 7 evaluation metrics, benchmarks, and reporting."""

import csv
import math
from pathlib import Path

from config.settings import get_default_settings
from evaluation import (
    compute_grid_path_length,
    compute_travel_distance,
    export_benchmark_csv,
    export_navigation_csv,
    export_summary_csv,
    generate_charts,
    generate_random_occupancy_grid,
    run_all_navigation_experiments,
    run_planning_benchmark,
    summarize_values,
)
from planning import SQRT2


def test_path_length_and_travel_distance() -> None:
    """Path length and travel distance helpers should handle empty and valid inputs."""
    assert compute_grid_path_length([]) == 0.0
    assert compute_grid_path_length([(0, 0)]) == 0.0
    assert math.isclose(
        compute_grid_path_length([(0, 0), (0, 1), (1, 2)]),
        1.0 + SQRT2,
    )

    assert compute_travel_distance([]) == 0.0
    assert math.isclose(
        compute_travel_distance([(0.0, 0.0), (3.0, 4.0)]),
        5.0,
    )


def test_summarize_values_handles_empty_and_valid() -> None:
    """summarize_values should return zeros on empty input and exact stats."""
    empty = summarize_values([])
    assert empty.count == 0
    assert empty.mean == 0.0

    stats = summarize_values([10.0, 20.0, 30.0], [True, False, True])
    assert stats.count == 3
    assert math.isclose(stats.mean, 20.0)
    assert math.isclose(stats.median, 20.0)
    assert stats.minimum == 10.0
    assert stats.maximum == 30.0
    assert math.isclose(stats.success_rate, 2.0 / 3.0)


def test_deterministic_map_generation_and_benchmark() -> None:
    """Identical seeds should produce identical grids and valid benchmark results."""
    settings = get_default_settings()
    g1, s1, e1 = generate_random_occupancy_grid(settings, seed=42)
    g2, s2, e2 = generate_random_occupancy_grid(settings, seed=42)

    assert (s1, e1) == (s2, e2)
    assert (g1.get_grid() == g2.get_grid()).all()

    results = run_planning_benchmark(settings=settings, seeds=[42, 43])
    assert len(results) == 4  # 2 seeds x 2 algorithms


def test_navigation_experiments_and_csv_charts(tmp_path: Path) -> None:
    """Navigation experiments, CSV export, and chart generation should succeed."""
    settings = get_default_settings()
    bench = run_planning_benchmark(settings=settings, seeds=[100, 101])
    nav = run_all_navigation_experiments(settings=settings, max_steps=2400)

    assert len(nav) == 4
    by_name = {r.scenario: r for r in nav}
    assert by_name["static_navigation"].success is True
    assert by_name["static_navigation"].replan_count == 0
    assert by_name["static_navigation"].replanning_time_ms == 0.0
    assert by_name["dynamic_replanning"].success is True
    assert by_name["dynamic_replanning"].replan_count > 0
    assert by_name["dynamic_replanning"].replanning_time_ms >= 0.0
    assert by_name["no_path"].success is False
    assert by_name["recovery"].success is True

    b_csv = tmp_path / "bench.csv"
    n_csv = tmp_path / "nav.csv"
    s_csv = tmp_path / "summary.csv"
    export_benchmark_csv(bench, b_csv)
    export_navigation_csv(nav, n_csv)
    export_summary_csv(bench, s_csv, nav_results=nav)

    with b_csv.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 4

    with n_csv.open(encoding="utf-8") as f:
        nav_rows = list(csv.DictReader(f))
    assert len(nav_rows) == 4
    assert "replanning_time_ms" in nav_rows[0]

    with s_csv.open(encoding="utf-8") as f:
        sum_rows = list(csv.DictReader(f))
    assert any(r["metric"] == "replanning_time_ms" for r in sum_rows)

    charts = generate_charts(bench, nav, tmp_path)
    assert len(charts) == 5
    for chart in charts:
        assert chart.exists()
        assert chart.stat().st_size > 0
