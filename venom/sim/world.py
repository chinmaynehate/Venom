"""SimWorld: physics + measurements + rendering, the world the demos and tests run in.

    Physics   (physics.py)   MuJoCo, servo model, IMU, clock: all an RL environment needs
    Metrics   (metrics.py)   tilt, heading change, CoM trail, support margin
    Rendering (render.py)    video, live viewer, trail and goal markers
"""
from . import model as vm
from .metrics import Metrics
from .physics import Physics
from .render import Rendering


class SimWorld(Metrics, Rendering, Physics):
    def __init__(self, record=None, fps=30, size=(960, 540), start_height=vm.START_Z, electronics_xy=(0.0, 0.0),
                 terrain=None, imu="realistic", imu_seed=0, payload_kg=0.0, quality=None):
        Physics.__init__(self, start_height, electronics_xy, terrain, imu, imu_seed, payload_kg, quality)
        self._init_metrics()
        self._init_render(record, fps, size)
