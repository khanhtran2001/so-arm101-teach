"""Forward / inverse kinematics for the SO-ARM101 (5 DOF + gripper).

Model
-----
The SO-ARM101 is a "pan + planar 3-link" arm:

* J1 ``shoulder_pan``  - yaw about the base Z axis
* J2 ``shoulder_lift`` - pitch, angle of the upper arm from vertical
* J3 ``elbow_flex``    - pitch, relative to the upper arm
* J4 ``wrist_flex``    - pitch, relative to the forearm
* J5 ``wrist_roll``    - roll about the tool axis
* gripper              - 0 (closed) .. 100 (open), not part of the chain

All pitch joints share one vertical plane, so the reachable tool orientations
are exactly: tool yaw = pan angle, tool pitch, tool roll. That gives a square
5x5 problem with a closed-form solution, which is what makes smooth Cartesian
jogging (WORLD / TOOL / CYLINDRICAL modes) possible on a 5-DOF arm.

Angles are in **degrees** at the public API, lengths in **metres**.
Joint zero: upper arm, forearm and tool all pointing straight up.
Positive J2/J3/J4 lean the arm forward (away from the base).

Cartesian pose = (x, y, z, pitch, roll):
    pitch = tool elevation: 0 = horizontal forward, -90 = pointing straight down
    roll  = wrist roll angle (deg)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, asdict
from typing import Sequence

JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
NUM_ARM_JOINTS = 5


@dataclass
class ArmGeometry:
    """Link dimensions (m). Defaults approximate the SO-ARM101; tune to your build."""

    base_height: float = 0.119      # floor -> shoulder_lift axis
    shoulder_offset: float = 0.030  # horizontal offset of shoulder_lift axis from pan axis
    upper_arm: float = 0.116        # shoulder_lift -> elbow_flex
    forearm: float = 0.135          # elbow_flex -> wrist_flex
    tool: float = 0.110             # wrist_flex -> TCP (between the gripper jaws)
    floor_z: float = 0.005          # elbow / wrist / TCP may not go below this height (table)

    # joint limits in degrees: (min, max), gripper in percent open
    limits: list = field(default_factory=lambda: [
        (-110.0, 110.0),   # J1 pan
        (-100.0, 100.0),   # J2 lift
        (-20.0, 165.0),    # J3 elbow
        (-105.0, 105.0),   # J4 wrist flex
        (-160.0, 160.0),   # J5 wrist roll
        (0.0, 100.0),      # gripper
    ])

    def to_dict(self) -> dict:
        d = asdict(self)
        d["limits"] = [list(l) for l in self.limits]
        return d


@dataclass
class Pose:
    x: float
    y: float
    z: float
    pitch: float  # deg
    roll: float   # deg

    def as_list(self) -> list[float]:
        return [self.x, self.y, self.z, self.pitch, self.roll]

    @classmethod
    def from_list(cls, v: Sequence[float]) -> "Pose":
        return cls(*[float(a) for a in v[:5]])


class IKError(ValueError):
    """Target is outside the reachable workspace."""


class Kinematics:
    def __init__(self, geometry: ArmGeometry | None = None):
        self.g = geometry or ArmGeometry()

    # ------------------------------------------------------------------ FK
    def planar(self, q: Sequence[float]):
        """Return list of (r, z) points: shoulder, elbow, wrist, tcp (in arm plane)."""
        g = self.g
        t2 = math.radians(q[1])
        t23 = t2 + math.radians(q[2])
        t234 = t23 + math.radians(q[3])
        s = (g.shoulder_offset, g.base_height)
        e = (s[0] + g.upper_arm * math.sin(t2), s[1] + g.upper_arm * math.cos(t2))
        w = (e[0] + g.forearm * math.sin(t23), e[1] + g.forearm * math.cos(t23))
        t = (w[0] + g.tool * math.sin(t234), w[1] + g.tool * math.cos(t234))
        return [s, e, w, t], t234

    def fk(self, q: Sequence[float]) -> Pose:
        pts, phi = self.planar(q)
        r, z = pts[-1]
        pan = math.radians(q[0])
        return Pose(r * math.cos(pan), r * math.sin(pan), z, 90.0 - math.degrees(phi), float(q[4]))

    def fk_points(self, q: Sequence[float]) -> list[list[float]]:
        """3D points of base, shoulder, elbow, wrist, tcp (for drawing)."""
        pts, _ = self.planar(q)
        pan = math.radians(q[0])
        c, s = math.cos(pan), math.sin(pan)
        out = [[0.0, 0.0, 0.0]]
        out += [[r * c, r * s, z] for r, z in pts]
        return out

    def tool_frame(self, q: Sequence[float]):
        """Unit axes of the tool frame in world coords: (approach, up, side).

        approach = direction the gripper points, up = perpendicular in the arm
        plane, side = horizontal, perpendicular to the arm plane (right-handed).
        Roll is deliberately ignored so TOOL jog directions stay intuitive.
        """
        _, phi = self.planar(q)
        pan = math.radians(q[0])
        c, s = math.cos(pan), math.sin(pan)
        sp, cp = math.sin(phi), math.cos(phi)
        approach = (sp * c, sp * s, cp)
        up = (-cp * c, -cp * s, sp)
        side = (up[1] * approach[2] - up[2] * approach[1],
                up[2] * approach[0] - up[0] * approach[2],
                up[0] * approach[1] - up[1] * approach[0])
        return approach, up, side

    # ------------------------------------------------------------------ IK
    def ik(self, pose: Pose, q_ref: Sequence[float] | None = None, check_limits: bool = True) -> list[float]:
        """Closed-form IK. Returns 5 joint angles (deg). Raises IKError.

        ``q_ref`` keeps the pan continuous when the target passes near the
        base axis (pan is undefined at r == 0).
        """
        g = self.g
        r_xy = math.hypot(pose.x, pose.y)
        if r_xy < 1e-6:
            if q_ref is None:
                raise IKError("target on base axis, pan undefined")
            pan = math.radians(q_ref[0])
        else:
            pan = math.atan2(pose.y, pose.x)
        if q_ref is not None:
            # also allow the "reach behind" solution (r negative) if it is closer to q_ref
            alt = pan - math.pi if pan > 0 else pan + math.pi
            if abs(math.degrees(alt) - q_ref[0]) < abs(math.degrees(pan) - q_ref[0]):
                pan = alt
        # signed radial distance in the arm plane
        r = pose.x * math.cos(pan) + pose.y * math.sin(pan)
        phi = math.radians(90.0 - pose.pitch)
        wr = r - g.shoulder_offset - g.tool * math.sin(phi)
        wz = pose.z - g.base_height - g.tool * math.cos(phi)
        d2 = wr * wr + wz * wz
        L2, L3 = g.upper_arm, g.forearm
        c3 = (d2 - L2 * L2 - L3 * L3) / (2 * L2 * L3)
        if c3 > 1.0 + 1e-9 or c3 < -1.0 - 1e-9:
            raise IKError("target out of reach")
        c3 = max(-1.0, min(1.0, c3))
        t3 = math.acos(c3)  # elbow-up solution (bends forward)
        t2 = math.atan2(wr, wz) - math.atan2(L3 * math.sin(t3), L2 + L3 * math.cos(t3))
        t4 = phi - t2 - t3
        q = [math.degrees(pan), math.degrees(t2), math.degrees(t3), math.degrees(t4), float(pose.roll)]
        q[3] = _wrap180(q[3])
        if check_limits:
            bad = self.limit_violations(q)
            if bad:
                raise IKError("joint limit: " + ", ".join(f"J{i + 1}" for i in bad))
        return q

    def min_height(self, q: Sequence[float]) -> float:
        """Lowest point of elbow, wrist and TCP (m) - used for the table/floor guard."""
        pts, _ = self.planar(q)
        return min(z for _, z in pts[1:])

    def below_floor(self, q_new: Sequence[float], q_old: Sequence[float] | None = None) -> bool:
        """True if q_new is under the floor and (if q_old given) lower than q_old was.
        Moving *up* out of a floor violation is always allowed."""
        h = self.min_height(q_new)
        if h >= self.g.floor_z:
            return False
        return q_old is None or h < self.min_height(q_old) - 1e-9

    def limit_violations(self, q: Sequence[float]) -> list[int]:
        return [i for i, v in enumerate(q[:NUM_ARM_JOINTS])
                if v < self.g.limits[i][0] - 1e-6 or v > self.g.limits[i][1] + 1e-6]

    def clamp(self, q: Sequence[float]) -> list[float]:
        return [min(max(v, self.g.limits[i][0]), self.g.limits[i][1]) for i, v in enumerate(q)]


def _wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0
