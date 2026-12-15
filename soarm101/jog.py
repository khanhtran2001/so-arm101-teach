"""Teach-pendant style jog controller.

Coordinate systems (like a FANUC pendant's COORD key):

    JOINT  - each jog axis moves one joint            J1 J2 J3 J4 J5
    WORLD  - Cartesian in the base frame              X  Y  Z  P  R
    TOOL   - Cartesian in the gripper frame           Tx Ty Tz P  R  (Tz = approach)
    CYL    - cylindrical about the base axis          Rad Th Z P  R

Axis 6 is always the gripper.

Features:
    * speed override (1..100 %)            - like the pendant's +%/-% keys
    * continuous jog or incremental STEP   - FINE / MED / COARSE increments
    * axis locks                           - lock any axis so it can't move
    * acceleration-limited, smooth velocity
    * joint-limit / reach / singularity protection with alarm messages
    * point-to-point MOVE J / MOVE L motions for program playback
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence

from .kinematics import Kinematics, Pose, IKError, NUM_ARM_JOINTS

MODES = ["JOINT", "WORLD", "TOOL", "CYL"]
AXIS_LABELS = {
    "JOINT": ["J1 Pan", "J2 Lift", "J3 Elbow", "J4 Wrist", "J5 Roll", "Grip"],
    "WORLD": ["X", "Y", "Z", "Pitch", "Roll", "Grip"],
    "TOOL": ["Tx (up)", "Ty (side)", "Tz (approach)", "Pitch", "Roll", "Grip"],
    "CYL": ["Radius", "Theta", "Z", "Pitch", "Roll", "Grip"],
}
OVERRIDES = [1, 2, 5, 10, 25, 50, 75, 100]
# step name -> (linear m, angular deg, gripper %)
STEPS = {
    "CONT": None,
    "FINE": (0.0005, 0.5, 2.0),
    "MED": (0.002, 2.0, 5.0),
    "COARSE": (0.010, 10.0, 20.0),
}
NUM_AXES = 6


@dataclass
class JogLimits:
    joint_speed: float = 90.0     # deg/s at 100 %
    linear_speed: float = 0.15    # m/s at 100 %
    angular_speed: float = 90.0   # deg/s at 100 %
    gripper_speed: float = 150.0  # %/s at 100 %
    accel_time: float = 0.25      # s from 0 to full speed


@dataclass
class Motion:
    """A point-to-point move (MOVE J joint-interpolated / MOVE L linear)."""
    kind: str
    q0: list
    q1: list
    duration: float
    t: float = 0.0
    p0: Pose | None = None
    p1: Pose | None = None


def _smoothstep(s: float) -> float:
    s = max(0.0, min(1.0, s))
    return s * s * s * (s * (s * 6 - 15) + 10)  # quintic: zero vel+acc at both ends


@dataclass
class JogController:
    kin: Kinematics = field(default_factory=Kinematics)
    limits: JogLimits = field(default_factory=JogLimits)
    q: list = field(default_factory=lambda: [0.0, -10.0, 110.0, 60.0, 0.0, 50.0])
    mode: str = "JOINT"
    override: int = 25
    step: str = "CONT"
    locks: dict = field(default_factory=lambda: {m: set() for m in MODES})
    alarm: str = ""
    motion: Motion | None = None

    def __post_init__(self):
        self._vel = [0.0] * NUM_AXES
        self.home = list(self.q)

    # ------------------------------------------------------------ settings
    def set_mode(self, mode: str):
        if mode not in MODES:
            raise ValueError(mode)
        self.mode = mode
        self._vel = [0.0] * NUM_AXES

    def cycle_mode(self):
        self.set_mode(MODES[(MODES.index(self.mode) + 1) % len(MODES)])

    def change_override(self, direction: int):
        i = OVERRIDES.index(self.override) if self.override in OVERRIDES else 3
        self.override = OVERRIDES[max(0, min(len(OVERRIDES) - 1, i + direction))]

    def cycle_step(self):
        names = list(STEPS)
        self.step = names[(names.index(self.step) + 1) % len(names)]

    def toggle_lock(self, axis: int):
        s = self.locks[self.mode]
        s.symmetric_difference_update({axis})

    @property
    def labels(self):
        return AXIS_LABELS[self.mode]

    @property
    def pose(self) -> Pose:
        return self.kin.fk(self.q)

    # ------------------------------------------------------------- jogging
    def update(self, axes: Sequence[float], dt: float) -> list:
        """Continuous jog / motion tick. ``axes`` are 6 values in -1..1."""
        if self.motion is not None:
            self._update_motion(dt)
            return self.q
        if self.step != "CONT":
            axes = [0.0] * NUM_AXES
        ovr = self.override / 100.0
        locked = self.locks[self.mode]
        target = [0.0 if i in locked else max(-1.0, min(1.0, float(a))) * ovr for i, a in enumerate(axes)]
        dv = dt / max(self.limits.accel_time, 1e-3)
        for i in range(NUM_AXES):
            d = target[i] - self._vel[i]
            self._vel[i] += max(-dv, min(dv, d))
            if abs(self._vel[i]) < 1e-4 and target[i] == 0.0:
                self._vel[i] = 0.0
        if any(self._vel):
            deltas = self._scale(self._vel, dt)
            ok = self._apply(deltas)
            for i, good in enumerate(ok):
                if not good:
                    self._vel[i] = 0.0
        return self.q

    def step_jog(self, axis: int, direction: int) -> bool:
        """Incremental jog: one press = one increment (STEP mode)."""
        if self.motion is not None:
            return False
        if axis in self.locks[self.mode]:
            self.alarm = f"{self.labels[axis]} is locked"
            return False
        lin, ang, grip = STEPS[self.step] or STEPS["FINE"]
        d = [0.0] * NUM_AXES
        if axis == 5:
            d[5] = grip * direction
        elif self.mode == "JOINT" or axis >= 3:
            d[axis] = ang * direction
        elif self.mode == "CYL" and axis == 1:
            d[axis] = ang * direction
        else:
            d[axis] = lin * direction
        return self._apply(d)[axis]

    def _scale(self, v, dt):
        L = self.limits
        out = []
        for i, x in enumerate(v):
            if i == 5:
                s = L.gripper_speed
            elif self.mode == "JOINT" or i >= 3 or (self.mode == "CYL" and i == 1):
                s = L.joint_speed if self.mode == "JOINT" else L.angular_speed
            else:
                s = L.linear_speed
            out.append(x * s * dt)
        return out

    def _apply(self, d: Sequence[float]) -> list[bool]:
        """Apply per-axis deltas (mode units). Returns which axes succeeded."""
        ok = [True] * NUM_AXES
        # gripper is independent of mode
        if d[5]:
            lo, hi = self.kin.g.limits[5]
            g = self.q[5] + d[5]
            if g < lo or g > hi:
                ok[5] = False
                self.alarm = "Gripper at limit"
            self.q[5] = min(max(g, lo), hi)
        arm = list(d[:5])
        if not any(arm):
            return ok
        if self.mode == "JOINT":
            for i in range(5):
                if not arm[i]:
                    continue
                lo, hi = self.kin.g.limits[i]
                v = self.q[i] + arm[i]
                if v < lo or v > hi:
                    ok[i] = False
                    self.alarm = f"J{i + 1} at joint limit"
                q_new = list(self.q)
                q_new[i] = min(max(v, lo), hi)
                if self.kin.below_floor(q_new, self.q):
                    ok[i] = False
                    self.alarm = "Table limit - arm would hit the floor"
                    continue
                self.q[i] = q_new[i]
            return ok
        # Cartesian: try all axes together, then fall back to each axis alone
        try:
            self._cartesian(arm)
            self.alarm = ""
            return ok
        except IKError as e:
            msg = str(e)
        for i in range(5):
            if not arm[i]:
                continue
            single = [0.0] * 5
            single[i] = arm[i]
            try:
                self._cartesian(single)
            except IKError as e:
                ok[i] = False
                msg = str(e)
        self.alarm = f"{msg}"
        return ok

    def _cartesian(self, d):
        p = self.kin.fk(self.q)
        if self.mode == "WORLD":
            p.x += d[0]; p.y += d[1]; p.z += d[2]
        elif self.mode == "TOOL":
            a, u, s = self.kin.tool_frame(self.q)
            for k, axis in enumerate((u, s, a)):
                p.x += d[k] * axis[0]; p.y += d[k] * axis[1]; p.z += d[k] * axis[2]
        elif self.mode == "CYL":
            r = math.hypot(p.x, p.y)
            th = math.radians(self.q[0])
            # signed radius in the current arm plane
            r = p.x * math.cos(th) + p.y * math.sin(th)
            r += d[0]
            th += math.radians(d[1])
            p.x, p.y = r * math.cos(th), r * math.sin(th)
            p.z += d[2]
        p.pitch += d[3]
        p.roll += d[4]
        q_new = self.kin.ik(p, q_ref=self.q)
        if self.mode == "CYL" and d[1]:
            q_new[0] = self.q[0] + d[1]  # theta is exactly the pan joint
            if self.kin.limit_violations(q_new):
                raise IKError("J1 at joint limit")
        # singularity / flip guard: no joint may jump more than 15 deg in one tick
        jump = max(abs(a - b) for a, b in zip(q_new, self.q[:5]))
        if jump > 15.0:
            raise IKError("near singularity - use JOINT mode")
        if self.kin.below_floor(q_new, self.q):
            raise IKError("Table limit - arm would hit the floor")
        self.q[:5] = q_new

    # ----------------------------------------------------------- motions
    def move_j(self, q_target: Sequence[float], speed_pct: float | None = None):
        q1 = self.kin.clamp(list(q_target) + self.q[len(q_target):])
        spd = self.limits.joint_speed * (speed_pct or self.override) / 100.0
        dist = max(abs(a - b) for a, b in zip(q1, self.q))
        dur = max(0.2, 1.875 * dist / max(spd, 1e-3))  # quintic peak vel = 1.875 * avg
        for k in range(1, 41):
            qk = [a + (b - a) * k / 40 for a, b in zip(self.q, q1)]
            if self.kin.below_floor(qk):
                raise IKError("joint move would hit the floor - add a higher via point")
        self.motion = Motion("J", list(self.q), q1, dur)
        self._vel = [0.0] * NUM_AXES

    def move_l(self, q_target: Sequence[float], speed_pct: float | None = None):
        q1 = self.kin.clamp(list(q_target) + self.q[len(q_target):])
        p0, p1 = self.kin.fk(self.q), self.kin.fk(q1)
        spd = self.limits.linear_speed * (speed_pct or self.override) / 100.0
        dist = math.dist(p0.as_list()[:3], p1.as_list()[:3])
        rot = max(abs(p1.pitch - p0.pitch), abs(p1.roll - p0.roll))
        dur = max(0.2, 1.875 * max(dist / max(spd, 1e-4),
                                   rot / max(self.limits.angular_speed * (speed_pct or self.override) / 100, 1e-3)))
        # verify the whole path up front so we never stop half way
        qr = list(self.q)
        n = max(10, int(dur * 50))
        for k in range(1, n + 1):
            p = _lerp_pose(p0, p1, k / n)
            q = self.kin.ik(p, q_ref=qr)
            if max(abs(a - b) for a, b in zip(q, qr[:5])) > 20:
                raise IKError("linear path crosses a singularity - use MOVE J")
            if self.kin.below_floor(q):
                raise IKError("linear path goes below the floor")
            qr[:5] = q
        self.motion = Motion("L", list(self.q), q1, dur, p0=p0, p1=p1)
        self._vel = [0.0] * NUM_AXES

    def stop(self):
        self.motion = None
        self._vel = [0.0] * NUM_AXES

    @property
    def busy(self) -> bool:
        return self.motion is not None

    def _update_motion(self, dt):
        m = self.motion
        m.t += dt
        s = _smoothstep(m.t / m.duration)
        grip = m.q0[5] + (m.q1[5] - m.q0[5]) * s
        if m.kind == "J":
            self.q = [a + (b - a) * s for a, b in zip(m.q0, m.q1)]
        else:
            try:
                self.q[:5] = self.kin.ik(_lerp_pose(m.p0, m.p1, s), q_ref=self.q)
            except IKError as e:
                self.alarm = str(e)
                self.motion = None
                return
        self.q[5] = grip
        if m.t >= m.duration:
            self.q = list(m.q1)
            self.motion = None


def _lerp_pose(a: Pose, b: Pose, s: float) -> Pose:
    return Pose(*[x + (y - x) * s for x, y in zip(a.as_list(), b.as_list())])
