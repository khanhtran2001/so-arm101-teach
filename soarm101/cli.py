"""Command line:  soarm101 serve | calibrate | scan"""
from __future__ import annotations

import argparse
import logging
import sys

from .hardware import SimBackend, FeetechBackend, FeetechBus, Calibration, JointCal
from .jog import JogController


def cmd_serve(a):
    from aiohttp import web
    from .server import RobotServer

    jog = JogController()
    if a.port:
        cal = Calibration.load(a.calibration) if a.calibration else Calibration()
        backend = FeetechBackend(a.port, cal)
        backend.connect()
        meas = backend.read()
        if meas:
            jog.q = jog.kin.clamp(meas)  # start from where the arm really is
        backend.set_torque(True)
    else:
        backend = SimBackend(jog.q)
    srv = RobotServer(backend, jog, program_dir=a.programs)
    print(f"SO-ARM101 teach pendant [{backend.name}] -> http://{a.host}:{a.http_port}")
    web.run_app(srv.app(), host=a.host, port=a.http_port, print=None, access_log=None)


def cmd_scan(a):
    bus = FeetechBus(a.port)
    found = [i for i in range(1, 21) if bus.ping(i)]
    print("servo IDs found:", found or "none")


def cmd_calibrate(a):
    """Capture offsets: put the arm in the reference pose, press Enter."""
    pose = [float(v) for v in a.pose.split(",")]
    bus = FeetechBus(a.port)
    ids = list(range(1, 7))
    for i in ids:
        bus.write_byte(i, 40, 0)  # torque off
    input(f"Torque is OFF. Move the arm to the reference pose {pose[:5]} (deg), "
          f"gripper fully CLOSED, then press Enter... ")
    closed = {i: bus.read_word(i, 56) for i in ids}
    input("Now OPEN the gripper fully and press Enter... ")
    opened = bus.read_word(6, 56)
    cal = Calibration()
    signs = [int(s) for s in a.signs.split(",")]
    for k, i in enumerate(ids):
        t = closed[i]
        if t is None:
            sys.exit(f"servo {i} did not answer")
        if k < 5:
            off = round(t - signs[k] * pose[k] / (360 / 4096))
            cal.joints[k] = JointCal(i, off, signs[k])
        else:
            span = abs(opened - t) or 1400
            cal.joints[k] = JointCal(i, t, 1 if opened >= t else -1, span)
    cal.save(a.out)
    print(f"saved {a.out}")


def main(argv=None):
    p = argparse.ArgumentParser(prog="soarm101", description="SO-ARM101 teach pendant & control library")
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("serve", help="start the web teach pendant (simulator unless --port)")
    s.add_argument("--port", help="serial port of the arm, e.g. /dev/ttyACM0 or COM5")
    s.add_argument("--calibration", default=None, help="calibration.json from `soarm101 calibrate`")
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--http-port", type=int, default=8000)
    s.add_argument("--programs", default="programs", help="folder for saved programs")
    s.set_defaults(fn=cmd_serve)

    c = sub.add_parser("calibrate", help="capture joint offsets at a reference pose")
    c.add_argument("--port", required=True)
    c.add_argument("--pose", default="0,0,90,90,0",
                   help="reference pose J1..J5 in deg (default: upper arm vertical, forearm horizontal, "
                        "gripper pointing down)")
    c.add_argument("--signs", default="1,1,1,1,1", help="direction of each joint, e.g. 1,-1,1,1,1")
    c.add_argument("--out", default="calibration.json")
    c.set_defaults(fn=cmd_calibrate)

    sc = sub.add_parser("scan", help="list servo IDs on the bus")
    sc.add_argument("--port", required=True)
    sc.set_defaults(fn=cmd_scan)

    a = p.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    a.fn(a)


if __name__ == "__main__":
    main()
