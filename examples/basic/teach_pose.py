"""Legacy active-motion example: executing or importing this file moves the arm toward
a hard-coded target. Lite1 teaching is lite1_pick_place.py --teach, a separate workflow.

Move arm to BASE_TARGET_POSE, then stop for teaching.

Connect to the UR robot, solve IK for BASE_TARGET_POSE, move the arm there,
then disconnect and exit — leaving the arm at the target pose ready for teaching.

Run from the ur3_ghand root:
    conda run -n grasp python examples/basic/teach_pose.py
"""

from __future__ import annotations

# Fix math3d compatibility with Python 3.10+
import collections
import collections.abc
if not hasattr(collections, "Iterable"):
    collections.Iterable = collections.abc.Iterable  # type: ignore

import math
import sys
from pathlib import Path

import urx

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from ur3_ghand.arm.urdf_kinematics.ur3_g5_kinematics import solve_target_pose_joints

# ── Config ──────────────────────────────────────────────────────────
UR_ROBOT_IP = "192.168.1.101"
TCP_POSE_IN_EE_LINK = [0.110000, 0.012500, -0.021651, 1.583515, 0.914243, 1.583515]

# Fixed z + orientation for pick pose (x, y come from camera)
BASE_TARGET_POSE = [-0.014113, -0.408501, 0.265325, 2.169816, 0.151431, 0.049960]

# ── Move to BASE_TARGET_POSE ────────────────────────────────────────

print(f"Connecting to robot at {UR_ROBOT_IP} ...")
rob = urx.Robot(UR_ROBOT_IP, use_rt=False)
print("Connected.")

print(f"BASE_TARGET_POSE: {[round(v, 6) for v in BASE_TARGET_POSE]}")
print(f"TCP_POSE_IN_EE_LINK: {[round(v, 6) for v in TCP_POSE_IN_EE_LINK]}")

current_joints = rob.getj()
target_joints = solve_target_pose_joints(
    TCP_POSE_IN_EE_LINK, BASE_TARGET_POSE, current_joints,
)

if target_joints is None:
    print("ERROR: No reachable IK solution for BASE_TARGET_POSE!")
    rob.close()
    sys.exit(1)

print(f"target_joints (rad): {[round(v, 6) for v in target_joints]}")
print(f"target_joints (deg): {[round(math.degrees(v), 3) for v in target_joints]}")

print("Moving arm to BASE_TARGET_POSE ...")
rob.movej(target_joints, acc=0.2, vel=0.2, wait=True)
print("Arm arrived at BASE_TARGET_POSE.")

# Disconnect so arm stays at position for teaching
rob.close()
print("Disconnected. Arm is at BASE_TARGET_POSE — ready for teaching.")
