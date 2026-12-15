"""Scripted pick & place with the library API (simulator unless you pass a serial port)."""
import sys
from soarm101 import Arm

arm = Arm(port=sys.argv[1] if len(sys.argv) > 1 else None)
for x, y in [(0.20, 0.08), (0.20, -0.08)]:
    arm.move_l(x=x, y=y, z=0.08, pitch=-90, speed=60)   # above
    arm.gripper(100)
    arm.move_l(z=0.02, speed=20)                          # approach straight down
    arm.gripper(0 if y > 0 else 100)                      # grab at first spot, release at second
    arm.move_l(z=0.08, speed=40)                          # retract
print("done", [round(v, 3) for v in arm.pose.as_list()])
