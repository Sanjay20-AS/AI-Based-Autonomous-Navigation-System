"""Repeatable simulation experiment runner across navigation scenarios."""

import time
from dataclasses import dataclass

from config.settings import Settings, get_default_settings
from control.path_follower import NavigationState
from evaluation.metrics import compute_travel_distance
from simulation.dynamic_obstacle import DynamicObstacle
from simulation.environment import SimulationEnvironment


@dataclass(frozen=True)
class NavigationTrialResult:
    """Measured metrics for a single simulation navigation trial."""

    scenario: str
    trial_id: int
    success: bool
    final_state: str
    steps: int
    elapsed_sim_time_s: float
    travel_distance_px: float
    replan_count: int
    replanning_time_ms: float
    collision_count: int
    wall_time_ms: float


def run_navigation_trial(
    scenario: str,
    trial_id: int,
    settings: Settings,
    dynamic_obstacles: list[DynamicObstacle] | None,
    max_steps: int = 2400,
) -> NavigationTrialResult:
    """Execute one deterministic simulation trial and record actual metrics."""
    if max_steps <= 0:
        raise ValueError(f"max_steps must be positive, got {max_steps}.")

    t0 = time.perf_counter()
    env = SimulationEnvironment(settings, dynamic_obstacles=dynamic_obstacles)
    dt = 1.0 / settings.fps

    positions: list[tuple[float, float]] = [env.robot.position]
    collision_count = 0
    steps = 0

    for _ in range(max_steps):
        env.step(dt)
        steps += 1
        positions.append(env.robot.position)

        if not env.path_follower.is_pose_safe(
            env.robot.x, env.robot.y, env.robot.radius
        ):
            collision_count += 1

        if env.path_follower.state == NavigationState.GOAL_REACHED:
            break
        if scenario == "no_path" and steps >= 60:
            break

    wall_ms = (time.perf_counter() - t0) * 1000.0
    final_state = env.path_follower.state.value

    return NavigationTrialResult(
        scenario=scenario,
        trial_id=trial_id,
        success=(env.path_follower.state == NavigationState.GOAL_REACHED),
        final_state=final_state,
        steps=steps,
        elapsed_sim_time_s=steps * dt,
        travel_distance_px=compute_travel_distance(positions),
        replan_count=env.replan_count,
        replanning_time_ms=env.replanning_time_seconds * 1000.0,
        collision_count=collision_count,
        wall_time_ms=wall_ms,
    )


def run_all_navigation_experiments(
    settings: Settings | None = None,
    max_steps: int = 2400,
) -> list[NavigationTrialResult]:
    """Run all 4 representative Phase 7 navigation scenarios."""
    cfg = settings or get_default_settings()
    results: list[NavigationTrialResult] = []

    # 1. Static-obstacle navigation
    results.append(
        run_navigation_trial(
            scenario="static_navigation",
            trial_id=0,
            settings=cfg,
            dynamic_obstacles=[],
            max_steps=max_steps,
        )
    )

    # 2. Dynamic-obstacle navigation requiring replanning
    results.append(
        run_navigation_trial(
            scenario="dynamic_replanning",
            trial_id=0,
            settings=cfg,
            dynamic_obstacles=None,
            max_steps=max_steps,
        )
    )

    # 3. No-path scenario
    no_path_blocker = DynamicObstacle(
        x=710.0,
        y=510.0,
        width=60.0,
        height=60.0,
        vx=0.0,
        vy=0.0,
        min_x=700.0,
        max_x=790.0,
        min_y=500.0,
        max_y=590.0,
    )
    results.append(
        run_navigation_trial(
            scenario="no_path",
            trial_id=0,
            settings=cfg,
            dynamic_obstacles=[no_path_blocker],
            max_steps=max_steps,
        )
    )

    # 4. Recovery scenario
    recovery_blocker = DynamicObstacle(
        x=720.0,
        y=520.0,
        width=40.0,
        height=40.0,
        vx=-60.0,
        vy=0.0,
        min_x=580.0,
        max_x=780.0,
        min_y=510.0,
        max_y=570.0,
    )
    results.append(
        run_navigation_trial(
            scenario="recovery",
            trial_id=0,
            settings=cfg,
            dynamic_obstacles=[recovery_blocker],
            max_steps=max_steps,
        )
    )

    return results
