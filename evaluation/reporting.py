"""CSV export and Matplotlib visualization for Phase 7 evaluation."""

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from evaluation.benchmark import BenchmarkTrialResult
from evaluation.experiment_runner import NavigationTrialResult
from evaluation.metrics import summarize_values


def export_benchmark_csv(
    results: list[BenchmarkTrialResult], output_path: Path
) -> None:
    """Export raw A* vs Dijkstra benchmark trials to CSV."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "trial_id",
        "seed",
        "algorithm",
        "movement_mode",
        "found",
        "path_length_cells",
        "path_cost",
        "expanded_nodes",
        "planning_time_ms",
    ]
    with output_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in results:
            writer.writerow(
                {
                    "trial_id": r.trial_id,
                    "seed": r.seed,
                    "algorithm": r.algorithm,
                    "movement_mode": r.movement_mode,
                    "found": r.found,
                    "path_length_cells": f"{r.path_length_cells:.4f}",
                    "path_cost": f"{r.path_cost:.4f}",
                    "expanded_nodes": r.expanded_nodes,
                    "planning_time_ms": f"{r.planning_time_ms:.4f}",
                }
            )


def export_navigation_csv(
    results: list[NavigationTrialResult], output_path: Path
) -> None:
    """Export raw navigation experiment trials to CSV."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "scenario",
        "trial_id",
        "success",
        "final_state",
        "steps",
        "elapsed_sim_time_s",
        "travel_distance_px",
        "replan_count",
        "replanning_time_ms",
        "collision_count",
        "wall_time_ms",
    ]
    with output_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in results:
            writer.writerow(
                {
                    "scenario": r.scenario,
                    "trial_id": r.trial_id,
                    "success": r.success,
                    "final_state": r.final_state,
                    "steps": r.steps,
                    "elapsed_sim_time_s": f"{r.elapsed_sim_time_s:.4f}",
                    "travel_distance_px": f"{r.travel_distance_px:.4f}",
                    "replan_count": r.replan_count,
                    "replanning_time_ms": f"{r.replanning_time_ms:.4f}",
                    "collision_count": r.collision_count,
                    "wall_time_ms": f"{r.wall_time_ms:.4f}",
                }
            )


def export_summary_csv(
    benchmark_results: list[BenchmarkTrialResult],
    output_path: Path,
    nav_results: list[NavigationTrialResult] | None = None,
) -> None:
    """Export aggregate A* vs Dijkstra summary statistics to CSV."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "algorithm",
        "metric",
        "count",
        "mean",
        "median",
        "std_dev",
        "min",
        "max",
        "success_rate",
    ]
    with output_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for algo in ("astar", "dijkstra"):
            subset = [r for r in benchmark_results if r.algorithm == algo]
            successes = [r.found for r in subset]
            for metric_name, vals in (
                ("planning_time_ms", [r.planning_time_ms for r in subset]),
                ("expanded_nodes", [float(r.expanded_nodes) for r in subset]),
                ("path_length_cells", [r.path_length_cells for r in subset]),
            ):
                stats = summarize_values(vals, successes)
                writer.writerow(
                    {
                        "algorithm": algo,
                        "metric": metric_name,
                        "count": stats.count,
                        "mean": f"{stats.mean:.4f}",
                        "median": f"{stats.median:.4f}",
                        "std_dev": f"{stats.std_dev:.4f}",
                        "min": f"{stats.minimum:.4f}",
                        "max": f"{stats.maximum:.4f}",
                        "success_rate": f"{stats.success_rate:.4f}",
                    }
                )
        if nav_results:
            nav_successes = [r.success for r in nav_results]
            replan_times = [r.replanning_time_ms for r in nav_results]
            stats = summarize_values(replan_times, nav_successes)
            writer.writerow(
                {
                    "algorithm": "navigation",
                    "metric": "replanning_time_ms",
                    "count": stats.count,
                    "mean": f"{stats.mean:.4f}",
                    "median": f"{stats.median:.4f}",
                    "std_dev": f"{stats.std_dev:.4f}",
                    "min": f"{stats.minimum:.4f}",
                    "max": f"{stats.maximum:.4f}",
                    "success_rate": f"{stats.success_rate:.4f}",
                }
            )


def generate_charts(
    benchmark_results: list[BenchmarkTrialResult],
    nav_results: list[NavigationTrialResult],
    output_dir: Path,
) -> list[Path]:
    """Generate and save Matplotlib comparison charts without a GUI display."""
    output_dir.mkdir(parents=True, exist_ok=True)
    saved: list[Path] = []

    astar_res = [r for r in benchmark_results if r.algorithm == "astar"]
    dijk_res = [r for r in benchmark_results if r.algorithm == "dijkstra"]

    # 1. Planning time comparison
    if astar_res and dijk_res:
        p1 = output_dir / "planning_time_comparison.png"
        fig, ax = plt.subplots(figsize=(7, 4))
        means = [
            summarize_values([r.planning_time_ms for r in astar_res]).mean,
            summarize_values([r.planning_time_ms for r in dijk_res]).mean,
        ]
        ax.bar(["A*", "Dijkstra"], means, color=["#1f77b4", "#ff7f0e"])
        ax.set_title("Mean Planning Time: A* vs Dijkstra")
        ax.set_ylabel("Planning Time (ms)")
        fig.tight_layout()
        fig.savefig(p1, dpi=150)
        plt.close(fig)
        saved.append(p1)

        # 2. Expanded nodes comparison
        p2 = output_dir / "expanded_nodes_comparison.png"
        fig, ax = plt.subplots(figsize=(7, 4))
        nodes = [
            summarize_values([float(r.expanded_nodes) for r in astar_res]).mean,
            summarize_values([float(r.expanded_nodes) for r in dijk_res]).mean,
        ]
        ax.bar(["A*", "Dijkstra"], nodes, color=["#1f77b4", "#ff7f0e"])
        ax.set_title("Mean Expanded Nodes: A* vs Dijkstra")
        ax.set_ylabel("Expanded Nodes")
        fig.tight_layout()
        fig.savefig(p2, dpi=150)
        plt.close(fig)
        saved.append(p2)

        # 3. Path length comparison
        p3 = output_dir / "path_length_comparison.png"
        fig, ax = plt.subplots(figsize=(7, 4))
        lengths = [
            summarize_values([r.path_length_cells for r in astar_res]).mean,
            summarize_values([r.path_length_cells for r in dijk_res]).mean,
        ]
        ax.bar(["A*", "Dijkstra"], lengths, color=["#1f77b4", "#ff7f0e"])
        ax.set_title("Mean Planned Path Length: A* vs Dijkstra")
        ax.set_ylabel("Path Length (grid cells)")
        fig.tight_layout()
        fig.savefig(p3, dpi=150)
        plt.close(fig)
        saved.append(p3)

    # 4. Navigation success rate & 5. Replanning count by scenario
    if nav_results:
        scenarios = [r.scenario for r in nav_results]
        success_vals = [100.0 if r.success else 0.0 for r in nav_results]
        p4 = output_dir / "navigation_success_rate.png"
        fig, ax = plt.subplots(figsize=(8, 4))
        ax.bar(scenarios, success_vals, color="#2ca02c")
        ax.set_ylim(0, 110)
        ax.set_title("Navigation Success by Scenario")
        ax.set_ylabel("Success (%)")
        fig.tight_layout()
        fig.savefig(p4, dpi=150)
        plt.close(fig)
        saved.append(p4)

        p5 = output_dir / "replanning_comparison.png"
        fig, ax = plt.subplots(figsize=(8, 4))
        replans = [r.replan_count for r in nav_results]
        ax.bar(scenarios, replans, color="#d62728")
        ax.set_title("Replanning Count by Scenario")
        ax.set_ylabel("Replan Count")
        fig.tight_layout()
        fig.savefig(p5, dpi=150)
        plt.close(fig)
        saved.append(p5)

    return saved
