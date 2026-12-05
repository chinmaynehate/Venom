"""The MuJoCo twin of the robot.

    from venom import sim
    world = sim.SimWorld()                       # headless; SimWorld(record="x") to film, terrain=... for rough ground
    venom, k = sim.make_robot(world)             # the robot's own code on simulated hardware
"""
from . import model as vm
from .hardware import SimHardware, make_robot
from .physics import Physics, StopSim
from .world import SimWorld

__all__ = ["SimWorld", "Physics", "SimHardware", "make_robot", "StopSim", "vm"]
