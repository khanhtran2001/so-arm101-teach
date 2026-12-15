"""Hardware backends.

``SimBackend``      - a simulated arm (motors follow with realistic lag)
``FeetechBackend``  - the real SO-ARM101: Feetech STS3215 bus servos over
                      the Waveshare / FE-URT-1 USB serial adapter (1 Mbaud)

Both expose the same small interface used by the server:

    connect() / close()
    write(q)              commanded angles in degrees (+ gripper %)
    read() -> list|None   measured angles
    set_torque(bool)      off = arm is limp and can be moved by hand
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field, asdict
from pathlib import Path
from typing import Sequence

TICKS_PER_REV = 4096
DEG_PER_TICK = 360.0 / TICKS_PER_REV


class Backend:
    name = "base"
    torque = True

    def connect(self): ...
    def close(self): ...
    def write(self, q: Sequence[float]): ...
    def read(self) -> list | None: ...
    def set_torque(self, on: bool): self.torque = on


# ---------------------------------------------------------------- simulator
class SimBackend(Backend):
    """Motors track the command with a speed limit and a first-order lag, so the
    UI shows the difference between *commanded* and *actual* like a real arm."""
    name = "SIM"

    def __init__(self, q0: Sequence[float], max_speed: float = 240.0, tau: float = 0.06):
        self.q = list(q0)
        self.cmd = list(q0)
        self.max_speed, self.tau = max_speed, tau
        self._t = time.monotonic()
        self.external: list | None = None  # set by tests / hand-guide simulation

    def write(self, q):
        self.cmd = list(q)

    def read(self):
        now = time.monotonic()
        dt, self._t = min(now - self._t, 0.1), now
        if not self.torque:
            return list(self.q)  # limp: stays where it is (or where a "hand" puts it)
        a = 1.0 - pow(2.718281828, -dt / self.tau)
        for i, (c, x) in enumerate(zip(self.cmd, self.q)):
            step = (c - x) * a
            lim = self.max_speed * dt
            self.q[i] = x + max(-lim, min(lim, step))
        return list(self.q)


# ---------------------------------------------------------------- calibration
@dataclass
class JointCal:
    id: int
    offset: int = 2048     # raw ticks when the joint is at 0 deg (gripper: closed)
    sign: int = 1          # +1 / -1, flips direction
    span: int = 1400       # gripper only: ticks between closed (0 %) and open (100 %)


@dataclass
class Calibration:
    joints: list = field(default_factory=lambda: [JointCal(i + 1) for i in range(6)])

    def to_ticks(self, q: Sequence[float]) -> list[int]:
        out = []
        for i, (c, v) in enumerate(zip(self.joints, q)):
            if i == 5:
                t = c.offset + c.sign * v / 100.0 * c.span
            else:
                t = c.offset + c.sign * v / DEG_PER_TICK
            out.append(int(round(max(0, min(TICKS_PER_REV - 1, t)))))
        return out

    def to_angles(self, ticks: Sequence[int]) -> list[float]:
        out = []
        for i, (c, t) in enumerate(zip(self.joints, ticks)):
            if i == 5:
                out.append((t - c.offset) * c.sign / c.span * 100.0)
            else:
                out.append((t - c.offset) * c.sign * DEG_PER_TICK)
        return out

    def save(self, path):
        Path(path).write_text(json.dumps({"joints": [asdict(j) for j in self.joints]}, indent=2))

    @classmethod
    def load(cls, path) -> "Calibration":
        d = json.loads(Path(path).read_text())
        return cls([JointCal(**j) for j in d["joints"]])


# ---------------------------------------------------------------- Feetech protocol
ADDR_TORQUE_ENABLE = 40
ADDR_ACCELERATION = 41
ADDR_GOAL_POSITION = 42
ADDR_PRESENT_POSITION = 56
INST_PING, INST_READ, INST_WRITE, INST_SYNC_READ, INST_SYNC_WRITE = 0x01, 0x02, 0x03, 0x82, 0x83
BROADCAST_ID = 0xFE


def checksum(body: Sequence[int]) -> int:
    return (~sum(body)) & 0xFF


def make_packet(servo_id: int, instruction: int, params: Sequence[int] = ()) -> bytes:
    body = [servo_id, len(params) + 2, instruction, *params]
    return bytes([0xFF, 0xFF, *body, checksum(body)])


def parse_status(buf: bytes):
    """Parse status packets from a byte buffer -> list of (id, error, params)."""
    out, i = [], 0
    while i + 6 <= len(buf):
        if buf[i] != 0xFF or buf[i + 1] != 0xFF:
            i += 1
            continue
        sid, ln = buf[i + 2], buf[i + 3]
        end = i + 4 + ln
        if end > len(buf):
            break
        body = buf[i + 2:end - 1]
        if checksum(body) == buf[end - 1]:
            out.append((sid, buf[i + 4], bytes(buf[i + 5:end - 1])))
            i = end
        else:
            i += 1
    return out


class FeetechBus:
    def __init__(self, port: str, baudrate: int = 1_000_000, timeout: float = 0.02, serial_obj=None):
        if serial_obj is None:
            import serial  # pyserial
            serial_obj = serial.Serial(port, baudrate, timeout=timeout)
        self.ser = serial_obj

    def close(self):
        self.ser.close()

    def _txrx(self, pkt: bytes, expect: int) -> bytes:
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        return self.ser.read(expect) if expect else b""

    def ping(self, sid: int) -> bool:
        return any(s == sid for s, _, _ in parse_status(self._txrx(make_packet(sid, INST_PING), 6)))

    def write_byte(self, sid: int, addr: int, value: int):
        self._txrx(make_packet(sid, INST_WRITE, [addr, value & 0xFF]), 6 if sid != BROADCAST_ID else 0)

    def read_word(self, sid: int, addr: int) -> int | None:
        res = parse_status(self._txrx(make_packet(sid, INST_READ, [addr, 2]), 8))
        for s, _, p in res:
            if s == sid and len(p) == 2:
                return p[0] | (p[1] << 8)
        return None

    def sync_write_words(self, addr: int, values: dict[int, int]):
        params = [addr, 2]
        for sid, v in values.items():
            params += [sid, v & 0xFF, (v >> 8) & 0xFF]
        self._txrx(make_packet(BROADCAST_ID, INST_SYNC_WRITE, params), 0)

    def sync_read_words(self, addr: int, ids: Sequence[int]) -> dict[int, int]:
        res = parse_status(self._txrx(make_packet(BROADCAST_ID, INST_SYNC_READ, [addr, 2, *ids]), 8 * len(ids)))
        return {s: p[0] | (p[1] << 8) for s, _, p in res if len(p) == 2}


class FeetechBackend(Backend):
    name = "SO-ARM101"

    def __init__(self, port: str, calibration: Calibration | None = None, bus: FeetechBus | None = None):
        self.port = port
        self.cal = calibration or Calibration()
        self.bus = bus
        self.ids = [j.id for j in self.cal.joints]
        self._last: list | None = None

    def connect(self):
        if self.bus is None:
            self.bus = FeetechBus(self.port)
        missing = [i for i in self.ids if not self.bus.ping(i)]
        if missing:
            raise RuntimeError(f"servos not responding: {missing} (check power / IDs / port)")
        for i in self.ids:
            self.bus.write_byte(i, ADDR_ACCELERATION, 254)

    def close(self):
        if self.bus:
            self.set_torque(False)
            self.bus.close()

    def set_torque(self, on: bool):
        super().set_torque(on)
        if on and self._last is not None:
            # avoid a jump: command the current position before enabling torque
            self.write(self._last)
        for i in self.ids:
            self.bus.write_byte(i, ADDR_TORQUE_ENABLE, 1 if on else 0)

    def write(self, q):
        if not self.torque:
            return
        ticks = self.cal.to_ticks(q)
        self.bus.sync_write_words(ADDR_GOAL_POSITION, dict(zip(self.ids, ticks)))

    def read(self):
        vals = self.bus.sync_read_words(ADDR_PRESENT_POSITION, self.ids)
        if len(vals) != len(self.ids):  # fall back to individual reads
            for i in self.ids:
                if i not in vals:
                    v = self.bus.read_word(i, ADDR_PRESENT_POSITION)
                    if v is not None:
                        vals[i] = v
        if len(vals) != len(self.ids):
            return self._last
        self._last = self.cal.to_angles([vals[i] for i in self.ids])
        return self._last
