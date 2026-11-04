"""Legacy G5 adaptive grasp example; execution controls real hardware using the
retained Python package. This is separate from the Lite1 fixed-point C++ workflow.

Fixed-target adaptive grasp, lift, place, and release demo.

Hard-coded target pose — no camera / no vision.
Run from the ur3_ghand root:
    python examples/extended/fixed_target_grasp.py
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from ur3_ghand.arm import HandWithArmSystem, SystemConfig

EXECUTE_ARM_HARDWARE = True
EXECUTE_HAND_HARDWARE = True
UR_ROBOT_IP = "192.168.1.101"
TCP_POSE_IN_EE_LINK = [0.110000, 0.012500, -0.021651, 1.583515, 0.914243, 1.583515]

# ★ 写死目标抓取位姿 [x, y, z, roll, pitch, yaw]，机器人基座坐标系
FIXED_TARGET_TCP_POSE = [0.048815, -0.472318, 0.073505, 2.190904, -0.016597, -0.111572]

LIFT_DISTANCE_M = 0.05
GRASP_OBJECT = "plastic_box"  # 工件材质，对应 demo_config.DEMO_SCENES
PLACE_HOLD_S = 5.0
GRASP_HOLD_TIME_S = 90.0
ARM_ACC = 0.5
ARM_VEL = 0.5


def main() -> None:
    config = SystemConfig(
        robot_ip=UR_ROBOT_IP,
        tcp_pose_in_ee_link=TCP_POSE_IN_EE_LINK,
        grasp_object=GRASP_OBJECT,
        lift_distance_m=LIFT_DISTANCE_M,
        place_hold_s=PLACE_HOLD_S,
        grasp_hold_time_s=GRASP_HOLD_TIME_S,
        arm_acc=ARM_ACC,
        arm_vel=ARM_VEL,
        run_arm=EXECUTE_ARM_HARDWARE,
        run_hand=EXECUTE_HAND_HARDWARE,
        hand_interface="enx00e04c665f71",
    )

    target = list(FIXED_TARGET_TCP_POSE)

    with HandWithArmSystem(config) as system:
        execute_hardware = EXECUTE_ARM_HARDWARE or EXECUTE_HAND_HARDWARE
        if execute_hardware:
            success = system.grasp(target)
        else:
            plan = system.plan(target)
            print("planned_joints:", plan)
            success = bool(plan)

        print("state:", system.snapshot())

        if not success:
            raise SystemExit("Grasp plan/execution failed")


if __name__ == "__main__":
    main()
