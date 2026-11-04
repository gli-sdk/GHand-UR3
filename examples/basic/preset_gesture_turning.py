"""Legacy G5 / UR3 example. Uses the retained Python package, not the Lite1 C++ bridge.
See docs/legacy-g5.md for dependencies and hardware requirements.
"""
from __future__ import annotations

import collections
import collections.abc
import logging
from pathlib import Path
import sys
import time
from typing import Mapping

if not hasattr(collections, "Iterable"):
    collections.Iterable = collections.abc.Iterable  # type: ignore[attr-defined]

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from ur3_ghand.adaptive_grasp.grasp_presets import ACTIVE_PRE_GRASP_JOINTS, pose_degrees
from ur3_ghand.hand import (
    CommType,
    CommunicationError,
    CtrlMode,
    ErrorCode,
    GHand,
    HandStateError,
    JointCommand,
    JointId,
    ProductType,
    State,
    configure_logging,
)


configure_logging(level=logging.INFO)

# 微调这里的角度即可。单位是度，字段名与 grasp_presets.pose_degrees 保持一致。

# TUNING_POSE_DEGREES = pose_degrees(
#         lf_mcp=45.0,
#         lf_pip=15.0,
#         rf_mcp=35.0,
#         rf_pip=35.0,
#         mf_mcp=35.0,
#         mf_pip=36.0,
#         ff_mcp=55.0,
#         ff_pip=25.0,
#         thumb_rotation=0.0,
#         thumb_swing=90.0,
#         thumb_mcp=15.0,
#         thumb_pip=5.0,  
#     )
TUNING_POSE_DEGREES = pose_degrees(
        thumb_mcp=5,
        thumb_tmc_fe=5,
        thumb_tmc_aa=90,
        thumb_tmc_ps=15,
        ff_pip=32,
        ff_mcp=25,
        mf_pip=30,
        mf_mcp=28,
        # rf_pip=36,
        # rf_mcp=32,
        # lf_pip=29,
        # lf_mcp=29,

        # lf_mcp=0,
        # lf_pip=0,
        # rf_mcp=0,
        # rf_pip=0,
        # mf_mcp=0,
        # mf_pip=0,
        # ff_mcp=0,
        # ff_pip=0,
        # thumb_tmc_fe=0,
        # thumb_tmc_aa=89,
        # thumb_tmc_ps=0,
    )



# TUNING_POSE_DEGREES = pose_degrees(
#     thumb_rotation = 0.0,
#     thumb_swing = 0.0,
# )
# layer_bottle = pos

# mouse鼠标：target_tcp_pose_in_robot_base = [0.249648, -0.398168, 0.068085, 2.181154, -0.519216, -0.358774]
# mouse_pose = pose_degrees(
#     rf_mcp=30.0,
#     rf_pip=10.0,
#     mf_mcp=30.0,
#     mf_pip=20.0,
#     ff_mcp=30.0,
#     ff_pip=10.0,
#     thumb_rotation=-5.0,
#     thumb_swing=85.0,
#     thumb_mcp=15.0,
#     thumb_pip=5.0,
# )

# tissues_pose = pose_degrees(
#     rf_mcp=20.0,
#     rf_pip=10.0,
#     mf_mcp=20.0,
#     mf_pip=10.0,
#     ff_mcp=20.0,
#     ff_pip=10.0,
#     thumb_rotation=0.0,
#     thumb_swing=85.0,
#     thumb_mcp=0.0,
#     thumb_pip=5.0,
# )
MOVE_SPEED = 80
MOVE_TORQUE = 80
SETTLE_TIME_S = 2.0
ADAPTER_ID = "enx00e04c665f71"


def build_joint_commands(
    pose: Mapping[JointId, float],
    *,
    speed: int = MOVE_SPEED,
    torque: int = MOVE_TORQUE,
) -> list[JointCommand]:
    return [
        JointCommand(
            id=joint_id,
            angle=float(pose.get(joint_id, 0.0)),
            speed=speed,
            torque=torque,
        )
        for joint_id in ACTIVE_PRE_GRASP_JOINTS
    ]


def print_pose_commands(commands: list[JointCommand]) -> None:
    print("\nTarget pose:")
    for command in commands:
        print(
            f"  {JointId(command.id).name:<15}"
            f" angle={command.angle:6.2f} deg"
            f" speed={command.speed:3d}"
            f" torque={command.torque:3d}"
        )


def print_current_joints(hand: GHand) -> None:
    current_joints = hand.get_joints()
    print("\nCurrent joint states:")
    for joint in current_joints:
        if joint.id in TUNING_POSE_DEGREES:
            print(
                f"  {JointId(joint.id).name:<15}"
                f" state={State(joint.state).name:<18}"
                f" error={ErrorCode(joint.error).name:<28}"
                f" angle={joint.angle:6.2f} deg"
                f" speed={joint.speed}"
                f" torque={joint.torque}"
            )


def main() -> None:
    commands = build_joint_commands(TUNING_POSE_DEGREES)
    print_pose_commands(commands)

    hand = GHand(product_type=ProductType.G5, comm_type=CommType.ETHERCAT)
    connected = hand.open(ADAPTER_ID)

    try:
        if not connected:
            print("Connection failed")
            return

        result = hand.move_joints(commands, mode=CtrlMode.POSITION)
        if not result:
            print("Failed to send joint command")
            return

        time.sleep(SETTLE_TIME_S)
        print_current_joints(hand)
    except KeyboardInterrupt:
        print("\nProgram interrupted by user.")
    except HandStateError as exc:
        print(f"\n[Hand State Error] {exc}")
    except GHandError as exc:
        print(f"\n[Unexpected Error] {type(exc).__name__}: {exc}")
    finally:
        hand.close()
        time.sleep(0.5)
        print("\n--- Demo ended, disconnected ---")


if __name__ == "__main__":
    main()
