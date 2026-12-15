"""Scriptable Python API.

    from soarm101 import Arm
    arm = Arm()                          # simulator
    arm = Arm(port="/dev/ttyACM0")       # real arm (uses calibration.json if present)
    arm.move_j([0, 20, 90, 60, 0, 80])   # joint move (deg, gripper %)
    arm.move_l(x=0.20, y=0.0, z=0.08, pitch=-90)   # straight-line move of the gripper
    arm.jog("WORLD", z=-1, seconds=0.5)            # jog like the pendant
    arm.gripper(0)                                  # close
"""
from __future__ import annotations

import time
from pathlib import Path

from .hardware import SimBackend, FeetechBackend, Calibration
from .jog import JogController, NUM_AXES
from .kinematics import Pose

_AXIS_KEYS = {
    "JOINT": ["j1", "j2", "j3", "j4", "j5", "grip"],
    "WORLD": ["x", "y", "z", "pitch", "roll", "grip"],
    "TOOL": ["tx", "ty", "tz", "pitch", "roll", "grip"],
    "CYL": ["radius", "theta", "z", "pitch", "roll", "grip"],
}


class Arm:
    def __init__(self, port: str | None = None, calibration: str | Path | None = "calibration.json",
                 rate_hz: float = 50.0):
        self.jog_ctl = JogController()
        if port:
            cal = Calibration.load(calibration) if calibration and Path(calibration).exists() else Calibration()
            self.backend = FeetechBackend(port, cal)
            self.backend.connect()
            meas = self.backend.read()
            if meas:
                self.jog_ctl.q = list(meas)
            self.backend.set_torque(True)
        else:
            self.backend = SimBackend(self.jog_ctl.q)
        self.dt = 1.0 / rate_hz

    # --------------------------------------------------------------- state
    @property
    def joints(self) -> list:
        return list(self.jog_ctl.q)

    @property
    def pose(self) -> Pose:
        return self.jog_ctl.pose

    def measured(self) -> list | None:
        return self.backend.read()

    # --------------------------------------------------------------- motion
    def _run(self, axes=None, max_time=None):
        t0 = time.monotonic()
        axes = axes or [0.0] * NUM_AXES
        while True:
            self.jog_ctl.update(axes, self.dt)
            self.backend.write(self.jog_ctl.q)
            self.backend.read()
            time.sleep(self.dt)
            if max_time is None and not self.jog_ctl.busy:
                return
            if max_time is not None and time.monotonic() - t0 >= max_time:
                return

    def move_j(self, q, speed: int = 50):
        self.jog_ctl.move_j(q, speed)
        self._run()

    def move_l(self, x=None, y=None, z=None, pitch=None, roll=None, speed: int = 50):
        p = self.pose
        target = Pose(*(v if v is not None else c for v, c in zip((x, y, z, pitch, roll), p.as_list())))
        q = self.jog_ctl.kin.ik(target, q_ref=self.jog_ctl.q) + [self.jog_ctl.q[5]]
        self.jog_ctl.move_l(q, speed)
        self._run()

    def gripper(self, percent_open: float, speed: int = 50):
        self.move_j(self.jog_ctl.q[:5] + [percent_open], speed)

    def jog(self, mode: str = "JOINT", seconds: float = 0.5, override: int | None = None, **axes):
        """Jog for a while, e.g. ``arm.jog("TOOL", tz=1, seconds=1)``. Values -1..1."""
        self.jog_ctl.set_mode(mode)
        if override:
            self.jog_ctl.override = override
        v = [float(axes.get(k, 0.0)) for k in _AXIS_KEYS[mode]]
        self._run(v, seconds)
        self._run([0.0] * NUM_AXES, self.jog_ctl.limits.accel_time + 0.05)  # ramp down

    def close(self):
        self.backend.close()
