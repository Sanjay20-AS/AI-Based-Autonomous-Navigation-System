# AI-Based Autonomous Navigation System

A modular 2D autonomous mobile robot navigation simulation built with Python, Pygame, NumPy, and Matplotlib. The system simulates a differential-drive robot navigating a known 2D environment from a start pose to a goal while avoiding static and moving obstacles using occupancy grid mapping, A* / Dijkstra path planning, waypoint-following control, and reactive route replanning.

---

## Problem Statement

Autonomous mobile robots must plan collision-free paths and react safely when moving obstacles block their planned route. Evaluating path-planning algorithms, kinematics, and reactive replanning in a deterministic 2D simulation environment provides a reproducible testbed before deploying to physical hardware.

## Project Objectives

- Build a modular 2D Pygame simulation environment with static and dynamic obstacles.
- Represent the environment using a NumPy-based occupancy grid with robot-radius inflation and boundary clearance.
- Implement and benchmark A* and Dijkstra path-planning algorithms (4-directional and 8-directional).
- Model differential-drive robot kinematics and proportional waypoint-following control.
- Detect route blockages from moving obstacles, stop safely, and replan automatically with A*.
- Evaluate performance reproducibly using deterministic seeds, CSV exports, and Matplotlib charts.

## Implemented Features (Phases 1–8)

- **Centralized Configuration (`config/settings.py`)**: Validated `Settings` dataclass for window, grid, robot, kinematics, controller, dynamic obstacle, and color parameters.
- **2D Pygame Simulation (`simulation/`)**: Interactive simulation loop (`environment.py`), renderer (`visualization.py`), static rectangular obstacles (`obstacles.py`), patrolling dynamic obstacles (`dynamic_obstacle.py`, `dynamic_obstacle_manager.py`), robot state (`robot.py`), and differential-drive kinematics (`kinematics.py`).
- **Occupancy Grid Mapping (`mapping/`)**: NumPy `uint8` occupancy grid (`occupancy_grid.py`) with `robot_radius` inflation, boundary clearance, read-only view protection, and `(row, col)` / `(x, y)` coordinate transforms (`coordinate_transform.py`).
- **Path Planning (`planning/`)**: `PathPlanner` interface (`path_planner.py`) supporting A* (`astar.py`) and Dijkstra (`dijkstra.py`) with Manhattan and Octile heuristics (`heuristics.py`) and diagonal corner-cutting prevention.
- **Control & Reactive Replanning (`control/`)**: Proportional `WaypointController` (`waypoint_controller.py`), `PathFollower` with swept-motion collision safety (`path_follower.py`), and `ObstacleMonitor` (`obstacle_monitor.py`).
- **Evaluation & Reporting (`evaluation/`)**: A* vs Dijkstra benchmarking (`benchmark.py`), four navigation scenario trials (`experiment_runner.py`), statistical summaries (`metrics.py`), and CSV/chart generation (`reporting.py`).

## System Architecture

```text
config/settings.py  --->  simulation/environment.py (main loop & coordination)
                                 |
         +-----------------------+-----------------------+
         v                       v                       v
  mapping/                 planning/                 control/
  - OccupancyGrid          - PathPlanner             - WaypointController
  - CoordinateTransform    - A* / Dijkstra           - PathFollower
                                                     - ObstacleMonitor
```

## Technologies and Dependencies

- **Python**: `>=3.11` (verified on Python 3.11.9)
- **Pygame** (`>=2.6.1,<3.0.0`): 2D simulation window and rendering
- **NumPy** (`>=2.4.6,<3.0.0`): Occupancy grid storage and operations
- **Matplotlib** (`>=3.11.2,<4.0.0`): Evaluation charts (`Agg` headless backend)
- **pytest** (`>=9.2.0,<10.0.0`): Automated unit and integration testing
- **Ruff** (`>=0.17.7,<1.0.0`): Linting and code quality checks

## Project Directory Structure

```text
AI-Based-Autonomous-Navigation-System/
├── README.md
├── requirements.txt
├── pyproject.toml
├── LICENSE
├── .gitignore
├── config/
│   ├── __init__.py
│   └── settings.py
├── simulation/
│   ├── __init__.py
│   ├── environment.py
│   ├── robot.py
│   ├── obstacles.py
│   ├── dynamic_obstacle.py
│   ├── dynamic_obstacle_manager.py
│   ├── kinematics.py
│   └── visualization.py
├── mapping/
│   ├── __init__.py
│   ├── coordinate_transform.py
│   └── occupancy_grid.py
├── planning/
│   ├── __init__.py
│   ├── _common.py
│   ├── astar.py
│   ├── dijkstra.py
│   ├── heuristics.py
│   └── path_planner.py
├── control/
│   ├── __init__.py
│   ├── obstacle_monitor.py
│   ├── path_follower.py
│   └── waypoint_controller.py
├── evaluation/
│   ├── __init__.py
│   ├── benchmark.py
│   ├── experiment_runner.py
│   ├── metrics.py
│   └── reporting.py
├── scripts/
│   ├── run_simulation.py
│   └── run_evaluation.py
├── tests/
│   ├── test_settings.py
│   ├── test_simulation.py
│   ├── test_mapping.py
│   ├── test_planning.py
│   ├── test_kinematics.py
│   ├── test_control.py
│   ├── test_path_follower.py
│   ├── test_dynamic_obstacle.py
│   ├── test_obstacle_monitor.py
│   ├── test_replanning.py
│   └── test_evaluation.py
├── docs/
│   └── architecture.md
├── results/
│   └── *.csv, *.png
└── assets/
    ├── screenshots/
    │   └── .gitkeep
    └── demo/
        └── .gitkeep
```

## Installation (Windows PowerShell)

### Prerequisites

- Python 3.11 or later, compatible with the dependency constraints.
- Git (optional, for cloning the repository).

### 1. Clone the repository

```powershell
git clone https://github.com/Sanjay20-AS/AI-Based-Autonomous-Navigation-System.git
cd AI-Based-Autonomous-Navigation-System
```

### 2. Create and activate a virtual environment

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
```

### 3. Install dependencies

```powershell
python -m pip install --upgrade pip
pip install -r requirements.txt
```

## Running the Simulation

Launch the Pygame simulation:

```powershell
python scripts/run_simulation.py
```

### Simulation Controls

- **`SPACE`**: Pause or resume the simulation. Both the robot and dynamic obstacles pause.
- **`R`**: Reset the robot pose, dynamic obstacles, occupancy grid, and initial A* path.
- **Window Close Button**: Exit the simulation cleanly.

## Running the Evaluation Suite

Run the evaluation framework:

```powershell
python scripts/run_evaluation.py
```

The evaluation script:

- Benchmarks A* against Dijkstra using 10 deterministic random seeds.
- Executes four navigation scenarios.
- Calculates navigation and planning metrics.
- Exports three CSV reports.
- Generates five Matplotlib PNG charts.

Generated reports are saved in the `results/` directory:

- `planning_benchmark.csv`
- `navigation_trials.csv`
- `evaluation_summary.csv`
- `planning_time_comparison.png`
- `expanded_nodes_comparison.png`
- `path_length_comparison.png`
- `navigation_success_rate.png`
- `replanning_comparison.png`

## Technical Overview

### A* and Dijkstra Path Planning

Both algorithms use `heapq` priority queues to search the occupancy grid using `(row, col)` coordinates.

Supported movement modes:

- **4-directional**: Cardinal movement with cost `1.0` and Manhattan heuristic for A*.
- **8-directional**: Cardinal movement with cost `1.0` and diagonal movement with cost `sqrt(2)`. A* uses the Octile heuristic.

Diagonal corner-cutting is prevented by checking the adjacent cardinal cells before allowing diagonal movement.

### Occupancy Grid Mapping

`OccupancyGrid` stores cell states in a NumPy `uint8` array:

- `0`: Free cell.
- `1`: Occupied cell.

The grid accounts for robot-radius obstacle inflation, route safety clearance, and boundary clearance. `CoordinateTransform` converts between world `(x, y)` coordinates and grid `(row, col)` coordinates.

### Differential-Drive Kinematics

The robot uses a differential-drive kinematic model with exact arc integration for non-zero angular velocity and straight-line integration near zero angular velocity.

The heading convention is:

- `theta = 0`: Positive x direction.
- `theta = pi/2`: Positive y direction in Pygame screen coordinates.

### Waypoint Following and Control

`WaypointController` uses proportional heading control, normalized heading error in `[-pi, pi)`, and linear speed scaling near waypoints. The robot rotates in place when its heading error exceeds `pi/3`.

`PathFollower` follows the planned route and checks swept-motion segments at the configured collision step size (`4.0 px`).

### Dynamic Obstacle Avoidance and Replanning

`ObstacleMonitor` checks remaining route segments against moving obstacles.

When a blockage is detected:

1. The robot stops immediately.
2. The occupancy grid is rebuilt using the updated obstacle positions.
3. A new route is planned using A*.
4. The robot resumes navigation if a valid route is available.
5. The robot remains safely blocked if no route can be found.

Replanning respects the configured `replan_cooldown_seconds`.

## Evaluation Results

The following results were obtained from the project evaluation execution on **14 December 2026**.

> **Important:** Planning and wall-clock timing measurements depend on the host machine and system load. Navigation scenarios each run one deterministic trial and demonstrate scenario behavior rather than statistically representative navigation success rates.

### A* vs Dijkstra Planning Benchmark

**10 deterministic seeds**

| Algorithm | Success Rate | Mean Planning Time | Mean Expanded Nodes |
| :--- | :---: | :---: | :---: |
| `A*` | 100.0% | 4.327 ms | 220.7 |
| **Dijkstra** | 100.0% | 19.439 ms | 1129.5 |

In this benchmark, A* expanded fewer nodes on average than Dijkstra while both algorithms achieved a 100% planning success rate.

### Navigation Scenario Demonstrations

| Scenario | Final State | Steps | Travel Distance | Replans | Collisions |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `static_navigation` | `GOAL_REACHED` | 1335 | 887.7 px | 0 | 0 |
| `dynamic_replanning` | `GOAL_REACHED` | 1683 | 1004.6 px | 5 | 0 |
| `no_path` | `BLOCKED` | 60 | 0.0 px | 0 | 0 |
| `recovery` | `GOAL_REACHED` | 2360 | 928.4 px | 18 | 0 |

The results demonstrate successful goal reaching in the static, dynamic replanning, and recovery scenarios. The no-path scenario correctly ends in a blocked state.

## Screenshots and Demonstration

No screenshot images are currently committed in `assets/screenshots/`.

To capture screenshots:

1. Run `python scripts/run_simulation.py`.
2. Capture the Pygame window during initial navigation.
3. Capture the simulation during dynamic obstacle replanning.
4. Save screenshots in `assets/screenshots/`.
5. Run `python scripts/run_evaluation.py` to generate the evaluation charts in `results/`.

On Windows, `Win + Shift + S` can be used to capture screenshots.

## Testing

### Automated Tests

Run the complete test suite:

```powershell
python -m pytest -v
```

The project contains **91 automated tests** covering configuration, simulation, mapping, planning, kinematics, control, path following, dynamic obstacles, replanning, and evaluation.

### Code Quality

Run Ruff:

```powershell
ruff check .
```

### Manual Testing

The project owner manually verified the application on **14 December 2026**, including:

- Pygame application launch and window controls.
- Pause and resume using `SPACE`.
- Simulation reset using `R`.
- Occupancy grid visualization.
- A* and Dijkstra path planning.
- Autonomous robot navigation.
- Static and dynamic obstacle avoidance.
- No-path handling and recovery.
- Evaluation execution and CSV/chart generation.

Manual testing is recorded separately from automated test results.

## Limitations

- **Simulation-only**: This project is not a physical robot implementation. It does not include hardware drivers or ROS 2 integration.
- **Known environment**: The system assumes known obstacle geometry. It does not implement SLAM, LiDAR/camera perception, or unknown-environment exploration.
- **Reactive collision checking**: Dynamic obstacle collision checking uses updated obstacle positions rather than full 4D space-time predictive collision avoidance.
- **Timing variability**: Planning and replanning timings depend on machine performance and system load.
- **Limited navigation trials**: Each navigation scenario currently runs one deterministic trial, so the results demonstrate behavior rather than statistical performance across multiple randomized trials.

## Future Improvements

- Simulated 2D LiDAR or range-based perception for unknown-environment exploration.
- Predictive trajectory planning for high-speed dynamic obstacles.
- Multi-seed statistical navigation trials across randomized dynamic-obstacle layouts.
- Additional path-planning algorithms and controller comparisons.
- More comprehensive visualization of robot trajectories and evaluation metrics.

## License

This project is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.
