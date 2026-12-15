"""Robot server: 50 Hz control loop + web teach pendant over WebSocket.

    browser (keyboard / gamepad / on-screen pendant)
        --ws-->  RobotServer.loop  --> JogController --> Backend (SIM or real arm)
        <--ws--  state @ 30 Hz (commanded + measured joints, pose, alarms, points)
"""
from __future__ import annotations

import asyncio
import json
import logging
import time
from pathlib import Path

from aiohttp import web, WSMsgType

from .jog import JogController, MODES, OVERRIDES, STEPS
from .kinematics import IKError
from .program import Program

log = logging.getLogger("soarm101")
WEB_DIR = Path(__file__).parent / "web"
CONTROL_HZ = 50
STATE_HZ = 30
INPUT_TIMEOUT = 0.3  # s without input -> stop (deadman safety)


class RobotServer:
    def __init__(self, backend, jog: JogController | None = None, program_dir: str | Path = "programs"):
        self.jog = jog or JogController()
        self.backend = backend
        self.program = Program()
        self.program_dir = Path(program_dir)
        self.axes = [0.0] * 6
        self.input_source = "-"
        self._last_input = 0.0
        self.estop = False
        self.hand_guide = False
        self.running = False      # program playback
        self.run_index = -1
        self._wait_until = 0.0
        self.q_act = list(self.jog.q)
        self.clients: set[web.WebSocketResponse] = set()
        self.message = ""

    # ------------------------------------------------------------ control loop
    async def control_loop(self):
        dt = 1.0 / CONTROL_HZ
        t_prev = time.monotonic()
        while True:
            t = time.monotonic()
            step = min(t - t_prev, 0.1)
            t_prev = t
            try:
                self.tick(step)
            except Exception:  # never let the loop die
                log.exception("control tick failed")
            await asyncio.sleep(max(0.0, dt - (time.monotonic() - t)))

    def tick(self, dt: float):
        meas = self.backend.read()
        if meas is not None:
            self.q_act = meas
        if self.hand_guide:
            # lead-through teaching: arm is limp, the model follows your hand
            self.jog.q = list(self.q_act)
            return
        if self.estop:
            return
        fresh = time.monotonic() - self._last_input < INPUT_TIMEOUT
        axes = self.axes if fresh and not self.running else [0.0] * 6  # no jogging during playback
        if self.running and not self.jog.busy:
            self._advance_program()
        self.jog.update(axes, dt)
        self.backend.write(self.jog.q)

    def _advance_program(self):
        pts = self.program.points
        if time.monotonic() < self._wait_until:
            return
        self.run_index += 1
        if self.run_index >= len(pts):
            self.running = False
            self.run_index = -1
            self.message = "Program finished"
            return
        self._goto(pts[self.run_index])
        self._wait_until = 0.0

    def _goto(self, p, kind=None):
        self.jog.alarm = ""
        try:
            if (kind or p.move) == "L":
                self.jog.move_l(p.q, p.speed)
            else:
                self.jog.move_j(p.q, p.speed)
            self.message = f"MOVE {kind or p.move} {p.name} {p.speed}%"
            if p.wait:
                self._wait_until = time.monotonic() + self.jog.motion.duration + p.wait
        except IKError as e:
            self.jog.alarm = f"{p.name}: {e}"
            self.running = False

    # ------------------------------------------------------------ commands
    def handle(self, msg: dict):
        try:
            self._handle(msg)
        except IKError as e:
            self.jog.alarm = str(e)

    def _handle(self, msg: dict):
        t = msg.get("type")
        if t == "input":
            self.axes = [float(a) for a in msg.get("axes", [0] * 6)][:6] + [0.0] * (6 - len(msg.get("axes", [])))
            self.input_source = msg.get("source", "-")
            self._last_input = time.monotonic()
            return
        if t != "cmd":
            return
        c = msg.get("cmd")
        j = self.jog
        pts = self.program.points
        idx = msg.get("index")
        if c == "set_mode":
            j.set_mode(msg["mode"])
        elif c == "cycle_mode":
            j.cycle_mode()
        elif c == "override":
            if "value" in msg:
                j.override = min(OVERRIDES, key=lambda o: abs(o - int(msg["value"])))
            else:
                j.change_override(int(msg.get("dir", 1)))
        elif c == "set_step":
            j.step = msg["step"] if msg["step"] in STEPS else "CONT"
        elif c == "cycle_step":
            j.cycle_step()
        elif c == "step":
            if not (self.estop or self.hand_guide or self.running):
                j.step_jog(int(msg["axis"]), int(msg["dir"]))
        elif c == "lock":
            j.toggle_lock(int(msg["axis"]))
        elif c == "estop":
            self.estop = True
            self.running = False
            j.stop()
            j.alarm = "E-STOP pressed - press RESET"
        elif c == "reset":
            self.estop = False
            j.alarm = ""
            self.message = "Reset"
            j.q = list(self.q_act)  # resume from where the arm really is
        elif c == "home":
            if not self.estop:
                self.running = False
                j.move_j(j.home)
                self.message = "Going HOME"
        elif c == "set_home":
            j.home = list(j.q)
            self.message = "Home position set"
        elif c == "record":
            p = self.program.add(j.q, msg.get("move", "J"), int(msg.get("speed", 50)))
            self.message = f"Recorded {p.name}"
        elif c == "touchup" and idx is not None and 0 <= idx < len(pts):
            pts[idx].q = [round(v, 3) for v in j.q]
            self.message = f"Touched up {pts[idx].name}"
        elif c == "delete" and idx is not None and 0 <= idx < len(pts):
            self.message = f"Deleted {pts.pop(idx).name}"
        elif c == "edit" and idx is not None and 0 <= idx < len(pts):
            p = pts[idx]
            if msg.get("move") in ("J", "L"):
                p.move = msg["move"]
            if "speed" in msg:
                p.speed = max(1, min(100, int(msg["speed"])))
            if "wait" in msg:
                p.wait = max(0.0, float(msg["wait"]))
        elif c == "goto" and idx is not None and 0 <= idx < len(pts):
            if not (self.estop or self.hand_guide):
                self.running = False
                self._goto(pts[idx], msg.get("move"))
        elif c == "run":
            if pts and not (self.estop or self.hand_guide):
                self.running, self.run_index = True, -1
                j.stop()
        elif c == "stop":
            self.running = False
            j.stop()
            self.message = "Stopped"
        elif c == "clear":
            self.program.points.clear()
        elif c == "hand_guide":
            on = bool(msg.get("on"))
            self.running = False
            j.stop()
            self.backend.set_torque(not on)
            self.hand_guide = on
            if not on:
                j.q = list(self.q_act)
            self.message = "Hand-guide ON: torque off, move the arm by hand" if on else "Hand-guide OFF"
        elif c == "save":
            name = _safe(msg.get("name") or self.program.name)
            self.program.name = name
            self.program.save(self.program_dir / f"{name}.json")
            self.message = f"Saved {name}.json"
        elif c == "load":
            name = _safe(msg.get("name", ""))
            path = self.program_dir / f"{name}.json"
            if path.exists():
                self.program = Program.load(path)
                self.message = f"Loaded {name}"
            else:
                self.message = f"No program {name}"

    def state(self) -> dict:
        j = self.jog
        p = j.pose
        a = j.kin.fk(self.q_act)
        approach, up, side = j.kin.tool_frame(j.q)
        return {
            "type": "state",
            "q": j.q, "q_act": self.q_act,
            "pose": p.as_list(), "pose_act": a.as_list(),
            "tool_frame": [approach, up, side],
            "mode": j.mode, "labels": j.labels, "override": j.override, "step": j.step,
            "locks": sorted(j.locks[j.mode]),
            "alarm": j.alarm, "message": self.message, "estop": self.estop,
            "hand_guide": self.hand_guide, "busy": j.busy, "running": self.running,
            "run_index": self.run_index, "backend": self.backend.name, "input": self.input_source,
            "program": self.program.to_dict(),
            "programs": sorted(f.stem for f in self.program_dir.glob("*.json")) if self.program_dir.exists() else [],
        }

    # ------------------------------------------------------------ web
    async def ws_handler(self, request):
        ws = web.WebSocketResponse(heartbeat=5)
        await ws.prepare(request)
        self.clients.add(ws)
        await ws.send_json({"type": "hello", "geometry": self.jog.kin.g.to_dict(),
                            "modes": MODES, "overrides": OVERRIDES, "steps": list(STEPS)})
        try:
            async for m in ws:
                if m.type == WSMsgType.TEXT:
                    try:
                        self.handle(json.loads(m.data))
                    except Exception as e:  # bad message must not kill the connection
                        log.warning("bad message %s: %s", m.data[:200], e)
        finally:
            self.clients.discard(ws)
            self.axes = [0.0] * 6  # client gone -> stop jogging
        return ws

    async def broadcast_loop(self):
        while True:
            if self.clients:
                data = json.dumps(self.state())
                for ws in list(self.clients):
                    try:
                        await ws.send_str(data)
                    except Exception:
                        self.clients.discard(ws)
            await asyncio.sleep(1.0 / STATE_HZ)

    def app(self) -> web.Application:
        app = web.Application()
        app.router.add_get("/ws", self.ws_handler)
        app.router.add_get("/", lambda r: web.FileResponse(WEB_DIR / "index.html"))
        app.router.add_static("/static", WEB_DIR)

        async def start(app):
            app["tasks"] = [asyncio.create_task(self.control_loop()), asyncio.create_task(self.broadcast_loop())]

        async def stop(app):
            for t in app["tasks"]:
                t.cancel()
            self.backend.close()

        app.on_startup.append(start)
        app.on_cleanup.append(stop)
        return app


def _safe(name: str) -> str:
    return "".join(ch for ch in str(name) if ch.isalnum() or ch in "-_")[:40] or "main"
