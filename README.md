# soarm101 — teach pendant for the SO-ARM101

Jog your SO-ARM101 the way you jog an industrial cobot: with **coordinate systems, speed override,
step jog, axis locks, a deadman switch and taught points**, from the **keyboard, a gamepad or the
on-screen pendant**. A live 3D view shows the arm moving: the solid model is where the real arm *is*
(measured by the servos), and the amber ghost is where it was *commanded* to go.

![screenshot](docs/screenshot.png)

## Quick start

```bash
pip install -e .                 # Python ≥ 3.9, installs aiohttp + pyserial
soarm101 serve                   # simulator  -> open http://127.0.0.1:8000
soarm101 serve --port /dev/ttyACM0 --calibration calibration.json   # real arm
```

Press **/** in the UI for all shortcuts.

No Python? Open `http://127.0.0.1:8000/?sim` (or any static copy of `soarm101/web/` with `?sim`) to run
the robot logic entirely in the browser (`web/sim.js`, a JS port of the kinematics and jog controller).
Use the Python server to drive the real arm.

## Control modes (the COORD key)

| Mode  | Axes 1-5                       | Use it for |
|-------|--------------------------------|------------|
| JOINT | J1 pan, J2 lift, J3 elbow, J4 wrist, J5 roll | Getting out of awkward poses, big moves |
| WORLD | X, Y, Z, Pitch, Roll (base frame) | Moving straight along the table; the gripper angle stays fixed |
| TOOL  | Tx (up), Ty (side), Tz (approach), Pitch, Roll | Moving in and out along the jaws to approach a part |
| CYL   | Radius, Theta, Z, Pitch, Roll   | Swinging around the base at a constant reach and height |

Axis 6 is always the gripper. More tools for precise work:

* **Speed override** 1 to 100 % (`-` / `=`), like the +%/−% keys on a pendant.
* **Jog type**: CONT (hold to move), or STEP FINE / MED / COARSE, where one press moves
  0.5 mm/0.5°, 2 mm/2° or 10 mm/10° (`I`).
* **Axis lock** (`1`…`6` or 🔒): a locked axis cannot move. Lock Z in WORLD to slide over a table at a
  fixed height, or lock Pitch to keep the gripper vertical.
* **Deadman**: hold `Shift` (keyboard) or `LT` (gamepad) to jog. If the input stops for 300 ms or the
  browser disconnects, the arm stops.
* **Protection**: joint limits, a reach check, a singularity/flip guard and a **table limit** (the elbow, wrist
  and TCP never go below `floor_z`). Each one shows an alarm banner.
* **E-STOP** (`Esc`) and **RESET** (`X`).
* **Hand guide**: turns torque off so you can move the real arm by hand. The 3D model follows, and you
  press `P` to teach points (lead-through teaching).
* **Program**: teach `P[n]` points as MOVE J or MOVE L, each with its own speed % and wait time. You can
  GO / TOUCH-UP / delete points, RUN the list, and save/load it as JSON in `programs/`.

### Keyboard
`Q/A W/S E/D R/F T/G` move axes 1-5 (+/−) · `Y/H` gripper · `Tab` next mode · `P`/`L` teach J/L point ·
`Enter` run · `Space` stop · `O` home · `C` clear trail.

### Gamepad (any browser "standard" pad: Xbox, PS, 8BitDo …)
Left stick: J1/J2 (or X/Y) · right stick: axis 3 and 4 · LB/RB: roll · D-pad ←/→: gripper ·
D-pad ↑/↓: override · X: mode · Y: jog type · A: teach · B: stop · Start: run · Back: home ·
**RT held = precision (20 %)**. Plug the pad in and press any button so the browser can see it.

## Using it as a library

```python
from soarm101 import Arm
arm = Arm()                        # simulator; Arm(port="/dev/ttyACM0") for hardware
arm.move_j([0, 20, 90, 60, 0, 80])            # degrees, gripper % open
arm.move_l(x=0.20, y=0.0, z=0.05, pitch=-90)  # straight line, gripper pointing down
arm.jog("TOOL", tz=1, seconds=0.5, override=10)
arm.gripper(0)
print(arm.pose, arm.joints)
```

Lower-level building blocks: `Kinematics` (closed-form FK/IK), `JogController` (all pendant logic,
no I/O), `FeetechBackend` / `SimBackend`, `Program`.

## Connecting the real arm

1. Find the servos: `soarm101 scan --port /dev/ttyACM0`. You should see IDs 1-6 (standard SO-101
   setup: 1 = pan … 6 = gripper).
2. Calibrate: `soarm101 calibrate --port /dev/ttyACM0`. Torque turns off. Put the arm in the reference
   pose: **upper arm vertical, forearm horizontal pointing forward, gripper pointing straight down, wrist
   roll centred, gripper closed**. Press Enter, open the gripper, press Enter again. This writes `calibration.json`.
3. Run `soarm101 serve --port /dev/ttyACM0 --calibration calibration.json`. Start at **1-5 %
   override**, jog each joint in JOINT mode, and check that the 3D model turns the same way as the real
   arm. If a joint turns the wrong way, recalibrate with `--signs`, e.g. `--signs 1,-1,1,1,1`.
4. Measure your arm and set the link lengths and joint limits in `ArmGeometry`
   (`soarm101/kinematics.py`). The defaults are close to the SO-101 but approximate, and Cartesian
   accuracy depends on them.

> ⚠️ The hardware driver follows the Feetech STS3215 protocol and passes tests against an emulated
> servo bus, but it has not been run on a physical arm yet. Keep a hand near the power switch the
> first time.

## How it works

```
browser (keyboard / gamepad / buttons) --WebSocket 30 Hz--> RobotServer (50 Hz loop)
                                                             └ JogController → IK → Backend (SIM | Feetech)
3D view + pendant  <--state 30 Hz (commanded + measured)---- ┘
```

The arm has a pan joint plus three pitch joints in one plane, so the tool pose
(x, y, z, pitch, roll) has an exact **closed-form IK**. That is why WORLD/TOOL/CYL jogging is
smooth on a 5-DOF arm. One limit to know: a 5-DOF arm cannot hold its tool *yaw* while moving
sideways, because yaw always equals the pan angle.

## Tests

```bash
pip install -e .[dev] && pytest     # kinematics, jog modes, locks, limits, MOVE L straightness, servo protocol, server
```
