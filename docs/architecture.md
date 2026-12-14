# System Architecture

This document outlines the planned modular architecture of the **AI-Based Autonomous Navigation System**. In Phase 1, only the package structure and centralized configuration (`config/`) are implemented; the remaining modules are scaffolded for upcoming phases.

## Module Overview

### `config/`
- **Status:** Implemented (Phase 1)
- **Purpose:** Provides centralized, validated application settings (`Settings` dataclass in `config/settings.py`), including window dimensions, grid resolution, robot parameters, and visualization colors.

### `simulation/`
- **Status:** Planned
- **Purpose:** Manages the 2D Pygame simulation loop, rendering of the grid, obstacles, robot, and planned paths, as well as stepping the environment state.

### `mapping/`
- **Status:** Planned
- **Purpose:** Maintains the 2D occupancy grid using NumPy arrays, handles coordinate conversions between world space (pixels) and grid space (rows/columns), and tracks static and dynamic obstacle cells.

### `planning/`
- **Status:** Planned
- **Purpose:** Implements global path-planning algorithms (A*, Dijkstra) and dynamic route replanning when newly detected obstacles block the current path.

### `control/`
- **Status:** Planned
- **Purpose:** Models differential-drive robot kinematics and implements local path-following and obstacle-avoidance controllers.

### `perception/`
- **Status:** Planned
- **Purpose:** Simulates onboard sensor readings (e.g., 2D range/lidar raycasting) to detect nearby static and dynamic obstacles within a sensor range.

### `evaluation/`
- **Status:** Planned
- **Purpose:** Collects and visualizes navigation performance metrics (path length, planning latency, collision count, and goal-completion rate) using Matplotlib, saving outputs to `results/`.
