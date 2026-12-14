"""Simulation package for the 2D autonomous navigation environment."""

from simulation.environment import SimulationEnvironment
from simulation.obstacles import Obstacle, create_default_obstacles
from simulation.robot import Robot
from simulation.visualization import Renderer

__all__ = [
    "Obstacle",
    "Renderer",
    "Robot",
    "SimulationEnvironment",
    "create_default_obstacles",
]
