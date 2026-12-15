import math
import random

import pytest

from soarm101 import Kinematics, Pose, IKError, JogController, Program, Calibration
from soarm101.hardware import make_packet, parse_status, checksum, FeetechBus, FeetechBackend, SimBackend
from soarm101.server import RobotServer

K = Kinematics()


def test_fk_zero_pose_points_straight_up():
    g = K.g
    p = K.fk([0, 0, 0, 0, 0])
    assert p.x == pytest.approx(g.shoulder_offset)
    assert p.z == pytest.approx(g.base_height + g.upper_arm + g.forearm + g.tool)
    assert p.pitch == pytest.approx(90)


def test_ik_roundtrip_random():
    rnd = random.Random(1)
    n = 0
    for _ in range(500):
        q = [rnd.uniform(-100, 100), rnd.uniform(-60, 80), rnd.uniform(5, 150), rnd.uniform(-90, 90), rnd.uniform(-150, 150)]
        p = K.fk(q)
        if math.hypot(p.x, p.y) < 0.02:
            continue
        q2 = K.ik(p, q_ref=q, check_limits=False)
        p2 = K.fk(q2)
        assert p2.as_list() == pytest.approx(p.as_list(), abs=1e-6)
        n += 1
    assert n > 400


def test_ik_out_of_reach():
    with pytest.raises(IKError):
        K.ik(Pose(1.0, 0, 0.1, 0, 0))


def jog_for(j, axes, seconds, dt=0.02):
    for _ in range(int(seconds / dt)):
        j.update(axes, dt)


def test_world_jog_moves_only_requested_axis():
    j = JogController(mode="WORLD", override=100)
    p0 = j.pose
    jog_for(j, [0, 0, 1, 0, 0, 0], 0.5)  # +Z
    p1 = j.pose
    assert p1.z > p0.z + 0.02
    assert (p1.x, p1.y, p1.pitch, p1.roll) == pytest.approx((p0.x, p0.y, p0.pitch, p0.roll), abs=1e-6)


def test_tool_jog_moves_along_approach():
    j = JogController(mode="TOOL", override=50)
    a, _, _ = K.tool_frame(j.q)
    p0 = j.pose
    jog_for(j, [0, 0, 1, 0, 0, 0], 0.3)
    p1 = j.pose
    d = [p1.x - p0.x, p1.y - p0.y, p1.z - p0.z]
    n = math.sqrt(sum(v * v for v in d))
    assert n > 0.005
    assert sum(u * v for u, v in zip(d, a)) / n == pytest.approx(1.0, abs=1e-3)


def test_cyl_theta_rotates_pan_keeps_radius_and_height():
    j = JogController(mode="CYL", override=100)
    p0 = j.pose
    jog_for(j, [0, 1, 0, 0, 0, 0], 0.4)
    p1 = j.pose
    assert j.q[0] > 10
    assert math.hypot(p1.x, p1.y) == pytest.approx(math.hypot(p0.x, p0.y), abs=1e-6)
    assert p1.z == pytest.approx(p0.z, abs=1e-6)


def test_lock_blocks_axis():
    j = JogController(mode="JOINT", override=100)
    j.toggle_lock(0)
    q0 = list(j.q)
    jog_for(j, [1, 0, 0, 0, 0, 0], 0.5)
    assert j.q == q0


def test_override_scales_speed():
    a, b = JogController(override=10), JogController(override=100)
    jog_for(a, [1, 0, 0, 0, 0, 0], 1.0)
    jog_for(b, [1, 0, 0, 0, 0, 0], 1.0)
    assert abs(b.q[0]) > 5 * abs(a.q[0]) > 0


def test_joint_limit_stops_and_alarms():
    j = JogController(override=100)
    jog_for(j, [1, 0, 0, 0, 0, 0], 5)
    assert j.q[0] == pytest.approx(K.g.limits[0][1])
    assert "limit" in j.alarm


def test_step_mode_increment():
    j = JogController(mode="WORLD", step="MED")
    z0 = j.pose.z
    assert j.step_jog(2, +1)
    assert j.pose.z - z0 == pytest.approx(0.002, abs=1e-9)
    jog_for(j, [0, 0, 1, 0, 0, 0], 0.5)  # continuous input ignored in step mode
    assert j.pose.z - z0 == pytest.approx(0.002, abs=1e-9)


def test_move_l_is_straight():
    j = JogController(override=100)
    p0 = j.pose
    target = K.ik(Pose(p0.x + 0.05, p0.y + 0.04, p0.z - 0.03, p0.pitch, 0), q_ref=j.q) + [20]
    j.move_l(target)
    worst = 0.0
    while j.busy:
        j.update([0] * 6, 0.02)
        p = j.pose
        # distance of p from the line p0->target
        p1 = K.fk(target)
        a = [p0.x, p0.y, p0.z]; b = [p1.x, p1.y, p1.z]; c = [p.x, p.y, p.z]
        ab = [y - x for x, y in zip(a, b)]; ac = [y - x for x, y in zip(a, c)]
        t = sum(u * v for u, v in zip(ab, ac)) / sum(u * u for u in ab)
        worst = max(worst, math.dist(c, [x + t * u for x, u in zip(a, ab)]))
    assert worst < 1e-6
    assert j.q == pytest.approx(target)


def test_program_names_and_roundtrip(tmp_path):
    pr = Program()
    pr.add([0] * 6); pr.add([1] * 6)
    pr.points.pop(0)
    assert pr.add([2] * 6).name == "P[3]"
    pr.save(tmp_path / "x.json")
    assert Program.load(tmp_path / "x.json").to_dict() == pr.to_dict()


# ------------------------------------------------------------------ feetech
def test_packet_format():
    # ping id 1: FF FF 01 02 01 FB  (from the Feetech manual)
    assert make_packet(1, 0x01) == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])


def test_parse_status_skips_garbage():
    body = [3, 4, 0, 0x10, 0x08]
    pkt = bytes([0x00, 0xFF, 0xFF, *body, checksum(body)])
    assert parse_status(pkt) == [(3, 0, bytes([0x10, 0x08]))]


def test_calibration_roundtrip(tmp_path):
    cal = Calibration()
    cal.joints[1].sign = -1
    q = [10, -20, 90, 45, -30, 60]
    assert cal.to_angles(cal.to_ticks(q)) == pytest.approx(q, abs=0.1)
    cal.save(tmp_path / "c.json")
    assert Calibration.load(tmp_path / "c.json").joints[1].sign == -1


class FakeServoSerial:
    """Emulates 6 STS3215 servos on a bus."""

    def __init__(self):
        self.pos = {i: 2048 for i in range(1, 7)}
        self.torque = {i: 0 for i in range(1, 7)}
        self.out = b""

    def reset_input_buffer(self): self.out = b""
    def close(self): pass
    def read(self, n): r, self.out = self.out[:n], self.out[n:]; return r

    def _status(self, sid, params=()):
        body = [sid, len(params) + 2, 0, *params]
        return bytes([0xFF, 0xFF, *body, checksum(body)])

    def write(self, pkt):
        sid, instr, params = pkt[2], pkt[4], pkt[5:-1]
        if instr == 0x01 and sid in self.pos:
            self.out += self._status(sid)
        elif instr == 0x03:
            if params[0] == 40:
                self.torque[sid] = params[1]
            self.out += self._status(sid)
        elif instr == 0x02:
            v = self.pos[sid]
            self.out += self._status(sid, [v & 0xFF, v >> 8])
        elif instr == 0x83:
            addr, ln, rest = params[0], params[1], params[2:]
            for k in range(0, len(rest), ln + 1):
                if addr == 42:
                    self.pos[rest[k]] = rest[k + 1] | (rest[k + 2] << 8)
        elif instr == 0x82:
            for s in params[2:]:
                v = self.pos[s]
                self.out += self._status(s, [v & 0xFF, v >> 8])


def test_feetech_backend_write_read():
    fake = FakeServoSerial()
    be = FeetechBackend("fake", bus=FeetechBus("fake", serial_obj=fake))
    be.connect()
    be.set_torque(True)
    assert all(fake.torque.values())
    q = [30, -45, 90, 10, 0, 50]
    be.write(q)
    assert be.read() == pytest.approx(q, abs=0.1)
    be.set_torque(False)
    be.write([0] * 6)  # ignored while limp
    assert be.read() == pytest.approx(q, abs=0.1)


# ------------------------------------------------------------------ server
def test_server_record_run_estop():
    srv = RobotServer(SimBackend([0, -10, 110, 60, 0, 50]), program_dir="/tmp/nonexistent-soarm")
    srv.handle({"type": "cmd", "cmd": "record"})
    srv.handle({"type": "cmd", "cmd": "set_mode", "mode": "JOINT"})
    srv.handle({"type": "cmd", "cmd": "override", "value": 100})
    srv.jog.q[0] = 40
    srv.handle({"type": "cmd", "cmd": "record", "move": "L"})
    assert [p.name for p in srv.program.points] == ["P[1]", "P[2]"]
    srv.handle({"type": "cmd", "cmd": "run"})
    for _ in range(400):
        srv.tick(0.02)
    assert not srv.running and srv.jog.q[0] == pytest.approx(40)
    srv.handle({"type": "cmd", "cmd": "estop"})
    srv.handle({"type": "input", "axes": [1, 0, 0, 0, 0, 0]})
    srv.tick(0.02)
    assert srv.jog.q[0] == pytest.approx(40)
    st = srv.state()
    assert st["estop"] and "E-STOP" in st["alarm"]


def test_floor_limit_world_and_joint():
    j = JogController(mode="WORLD", override=100)
    jog_for(j, [0, 0, -1, 0, 0, 0], 3)
    assert K.min_height(j.q) >= K.g.floor_z - 1e-9
    assert "floor" in j.alarm
    j2 = JogController(mode="JOINT", override=100)
    jog_for(j2, [0, 1, 0, 0, 0, 0], 3)   # lean forward into the table
    assert K.min_height(j2.q) >= K.g.floor_z - 1e-9


def test_move_j_rejects_path_through_floor():
    j = JogController()
    with pytest.raises(IKError):
        j.move_j([0, 90, 90, 0, 0, 50])
