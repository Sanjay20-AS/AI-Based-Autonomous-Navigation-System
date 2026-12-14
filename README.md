# AI-Based Autonomous Navigation System

A modular, Python-based 2D autonomous navigation simulation project designed to demonstrate how a virtual mobile robot can navigate from a starting position to a target while avoiding obstacles using intelligent path-planning and movement-control algorithms.

The project uses Pygame for simulation, NumPy for numerical computation, and Python-based navigation algorithms to develop and evaluate autonomous robot navigation in a controlled virtual environment.

## Problem Statement

Autonomous mobile robots need to navigate safely from a starting position to a target while avoiding obstacles. Developing and testing navigation algorithms in a controlled 2D simulation environment provides a practical way to study path planning, robot movement, collision detection, and dynamic obstacle avoidance without requiring physical robotic hardware.

This project focuses on developing a modular Python-based simulation in which a virtual differential-drive robot navigates through a known environment using occupancy grid mapping, A* and Dijkstra path-planning algorithms, and autonomous movement control.

## Project Objectives

- Develop a virtual 2D environment for autonomous robot navigation.
- Represent the environment using an occupancy grid.
- Implement A* and Dijkstra path-planning algorithms.
- Generate collision-free paths from a starting position to a target.
- Simulate differential-drive robot movement and autonomous navigation.
- Detect obstacles and prevent collisions.
- Support dynamic obstacles and automatic route replanning.
- Evaluate navigation performance using quantitative metrics.
- Visualize robot movement, paths, obstacles, and algorithm performance.

## Current Development Status

**Current Phase: Phase 7 — Testing, Experimentation, and Performance Evaluation (Completed)**

### Implemented

- Modular Python project structure.
- Centralized application configuration and validation.
- 2D Pygame simulation environment (`simulation/environment.py`, `simulation/visualization.py`) with visible grid, static obstacles (`simulation/obstacles.py`), moving dynamic obstacles (`simulation/dynamic_obstacle.py`, `simulation/dynamic_obstacle_manager.py`), robot representation (`simulation/robot.py`), planned path rendering, start marker, and goal indicator.
- Interactive simulation controls: `SPACE` (pause/resume), `R` (reset), and window close button.
- NumPy-based 2D occupancy grid (`mapping/occupancy_grid.py`) with robot-radius obstacle inflation, boundary clearance, and world/grid coordinate transforms (`mapping/coordinate_transform.py`).
- A* (`planning/astar.py`) and Dijkstra (`planning/dijkstra.py`) path-planning algorithms with Manhattan/Octile heuristics (`planning/heuristics.py`), 4-directional and 8-directional movement, diagonal corner-cutting prevention, and unified `PathPlanner` interface (`planning/path_planner.py`).
- Differential-drive kinematics (`simulation/kinematics.py`), proportional waypoint-following controller (`control/waypoint_controller.py`), path follower with swept-motion static/dynamic collision safety (`control/path_follower.py`), and reactive route blockage monitoring with automatic A* replanning (`control/obstacle_monitor.py`).
- Evaluation framework (`evaluation/metrics.py`, `evaluation/benchmark.py`, `evaluation/experiment_runner.py`, `evaluation/reporting.py`, `scripts/run_evaluation.py`) for deterministic A* vs Dijkstra benchmarking, 4-scenario navigation trials, CSV export, and Matplotlib charts in `results/`. Note: planning times are machine-dependent and represent simulation-only performance.
- Dependency and development-tool configuration.
- Project documentation and architecture overview.
- Initial application entry point.
- Initial configuration unit tests.
- Git and GitHub repository setup.

### Not Yet Implemented

The following capabilities are planned for subsequent phases:

- Pygame-based 2D simulation environment.
- Robot and obstacle visualization.
- Occupancy grid mapping.
- A* and Dijkstra path-planning algorithms.
- Differential-drive robot kinematics.
- Autonomous waypoint following.
- Collision detection and dynamic obstacle avoidance.
- Automatic path replanning.
- Navigation performance evaluation.

These features will be implemented incrementally according to the project roadmap.

## Planned Features and Development Roadmap

The project is divided into eight development phases.

### Phase 1 — Project Initialization and Environment Setup

- Establish the Python development environment.
- Create a modular project structure.
- Configure dependencies and development tools.
- Implement centralized application settings.
- Create initial tests and documentation.

**Status:** Completed.

### Phase 2 — Virtual Simulation Environment

- Develop a 2D simulation environment using Pygame.
- Create the simulation window and grid.
- Represent the robot, starting position, and goal.
- Introduce static obstacles.
- Implement simulation controls such as pause and reset.

### Phase 3 — Occupancy Grid Mapping

- Represent the environment using a NumPy-based occupancy grid.
- Convert between grid coordinates and world coordinates.
- Map obstacles into occupied grid cells.
- Implement boundary and collision-clearance handling.
- Visualize the occupancy grid.

### Phase 4 — A* and Dijkstra Path Planning

- Implement the A* path-planning algorithm.
- Implement Dijkstra's shortest-path algorithm.
- Support configurable grid connectivity.
- Prevent invalid diagonal movement through obstacles.
- Generate collision-free paths.
- Visualize explored cells and planned paths.
- Compare both algorithms using common test scenarios.

### Phase 5 — Autonomous Robot Movement and Control

- Implement a differential-drive robot motion model.
- Convert planned paths into navigation waypoints.
- Develop waypoint-following logic.
- Control linear and angular velocity.
- Implement goal detection and collision checking.
- Simulate autonomous robot movement along planned paths.

### Phase 6 — Dynamic Obstacle Avoidance and Replanning

- Introduce moving obstacles.
- Detect when planned paths become blocked.
- Update the occupancy grid when obstacles move.
- Stop or adjust robot movement when necessary.
- Recalculate paths using the planning algorithms.
- Resume navigation when a safe route becomes available.
- Handle situations where no valid path exists.

### Phase 7 — Testing, Experimentation, and Performance Evaluation

- Develop repeatable navigation scenarios.
- Compare A* and Dijkstra performance.
- Measure path length and planning time.
- Evaluate navigation success rate.
- Track collisions and replanning performance.
- Generate experiment results and visualizations.
- Export relevant metrics for analysis.

### Phase 8 — Documentation and Final Verification

- Complete technical documentation.
- Document architecture and algorithms.
- Add simulation screenshots and demonstration media.
- Document installation and execution procedures.
- Verify the complete application from a clean environment.
- Run final tests and code-quality checks.
- Prepare the project for GitHub portfolio presentation.

## Technology Stack

| Technology | Purpose |
|---|---|
| Python 3.11 | Primary programming language |
| Pygame | 2D simulation and visualization |
| NumPy | Numerical computation and occupancy grid representation |
| Matplotlib | Performance graphs and visualization |
| Pytest | Automated testing |
| Ruff | Code quality and linting |
| Git | Version control |
| GitHub | Source-code hosting and project portfolio |

### Future Optional Technologies

The following technologies are not required for the initial implementation:

- OpenCV — optional computer vision and obstacle detection.
- YOLO — optional deep-learning-based object detection.
- ROS 2 — potential future robotics middleware integration.
- Gazebo or Webots — potential future robotics simulation integration.

## Project Architecture

The project follows a modular architecture with clearly separated responsibilities.

| Module | Responsibility |
|---|---|
| `config/` | Centralized application settings and validation |
| `simulation/` | Virtual environment, robot, obstacles, and rendering |
| `mapping/` | Occupancy grid representation and mapping |
| `planning/` | A* and Dijkstra path-planning algorithms |
| `control/` | Robot movement, kinematics, and waypoint following |
| `perception/` | Optional future obstacle-detection capabilities |
| `evaluation/` | Navigation metrics and experiment analysis |
| `scripts/` | Application entry points |
| `tests/` | Automated unit and integration tests |
| `docs/` | Technical documentation |
| `assets/` | Screenshots and demonstration media |
| `results/` | Generated experiment results |

## Project Structure

```text
AI-Based-Autonomous-Navigation-System/
│
├── README.md
├── requirements.txt
├── pyproject.toml
├── .gitignore
├── LICENSE
│
├── config/
│   ├── __init__.py
│   └── settings.py
│
├── simulation/
│   └── __init__.py
│
├── mapping/
│   └── __init__.py
│
├── planning/
│   └── __init__.py
│
├── control/
│   └── __init__.py
│
├── perception/
│   └── __init__.py
│
├── evaluation/
│   └── __init__.py
│
├── scripts/
│   └── run_simulation.py
│
├── tests/
│   └── test_settings.py
│
├── docs/
│   └── architecture.md
│
├── results/
│   └── .gitkeep
│
└── assets/
    ├── screenshots/
    │   └── .gitkeep
    │
    └── demo/
        └── .gitkeep
```

Additional modules and test files will be introduced as development progresses.

## Installation and Setup

### Prerequisites

- Python 3.11 or a compatible newer Python version.
- Git.
- Windows, Linux, or macOS.

### 1. Clone the repository

```bash
git clone https://github.com/Sanjay20-AS/AI-Based-Autonomous-Navigation-System.git
```

### 2. Navigate to the project directory

```bash
cd AI-Based-Autonomous-Navigation-System
```

### 3. Create a virtual environment

**Windows (PowerShell):**

```powershell
py -3.11 -m venv .venv
```

**Linux / macOS:**

```bash
python3.11 -m venv .venv
```

### 4. Activate the virtual environment

**Windows (PowerShell):**

```powershell
.\.venv\Scripts\Activate.ps1
```

**Linux / macOS:**

```bash
source .venv/bin/activate
```

### 5. Install dependencies

```bash
python -m pip install -r requirements.txt
```

## Running the Project

From the project root directory, activate the virtual environment and execute:

```bash
python scripts/run_simulation.py
```

During Phase 1, the entry point validates the application configuration and displays initialization information. The interactive simulation will be introduced in Phase 2.

## Running Tests

Execute the automated test suite:

```bash
python -m pytest -v
```

Run code-quality checks:

```bash
python -m ruff check .
```

## Project Scope and Limitations

- The initial system operates entirely in a virtual 2D simulation environment.
- The initial environment is represented using a known occupancy grid.
- The project does not currently implement SLAM or unknown-environment exploration.
- Camera-based perception and real-world sensor integration are optional future extensions.
- Navigation results represent simulated robot behavior, not real-world autonomous driving performance.
- No physical robot hardware is required.

## Expected Outcomes

After completing all development phases, the project is expected to demonstrate:

- A working virtual autonomous mobile robot.
- Grid-based environment representation.
- A* and Dijkstra path planning.
- Autonomous robot movement and waypoint following.
- Static and dynamic obstacle handling.
- Automatic route replanning.
- Quantitative navigation performance evaluation.
- Reproducible simulation experiments and visual demonstrations.

These are project goals, not claims of already achieved results.

## Future Improvements

Potential extensions beyond the initial project scope include:

- Camera-based obstacle detection using OpenCV.
- Deep-learning-based object detection using YOLO.
- Sensor simulation and sensor-fusion experiments.
- Unknown-environment exploration and SLAM.
- ROS 2 integration.
- More advanced local path-planning algorithms.
- Additional robot models and simulation environments.

## License

This project is distributed under the MIT License. See the [LICENSE](LICENSE) file for details.

## Author

**Sanjay20-AS**

GitHub Repository:  
https://github.com/Sanjay20-AS/AI-Based-Autonomous-Navigation-System

---

*This project is being developed incrementally as an educational and engineering portfolio project focused on autonomous navigation, robotics simulation, path planning, and intelligent control.*