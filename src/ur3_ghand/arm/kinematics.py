from __future__ import annotations

import math
import time
from typing import Any, Sequence

from ur3_ghand.arm.urdf_kinematics import solve_target_pose_joints

from .state import JointAngles, Pose6, PoseJointSolveResult


_ARM_REACHED_TOLERANCE_RAD = math.radians(2.0)
_ARM_REACHED_TIMEOUT_S = 30.0
_ARM_REACHED_POLL_S = 0.5


def lifted_pose_in_robot_base(
    target_tcp_pose_in_robot_base: Sequence[float],
    lift_distance_m: float = 0.05,
) -> Pose6:
    """Return a TCP target lifted along robot base +Z."""
    if len(target_tcp_pose_in_robot_base) != 6:
        raise ValueError("target_tcp_pose_in_robot_base must contain 6 values")
    lifted_pose = [float(value) for value in target_tcp_pose_in_robot_base]
    lifted_pose[2] += lift_distance_m
    return lifted_pose


def solve_pose_joints_from_current(
    tcp_pose_in_ee_link: Sequence[float],
    current_joints: Sequence[float],
    target_tcp_pose_in_robot_base: Sequence[float],
) -> JointAngles | None:
    """Solve target UR joint angles for a desired TCP pose."""
    return solve_target_pose_joints(
        tcp_pose_in_ee_link,
        target_tcp_pose_in_robot_base,
        current_joints,
    )


def solve_pose_joints(
    rob: Any,
    tcp_pose_in_ee_link: Sequence[float],
    target_tcp_pose_in_robot_base: Sequence[float],
) -> PoseJointSolveResult:
    """Read current robot joints and solve target UR joint angles."""
    try:
        current_joints = rob.getj()
        joints = solve_pose_joints_from_current(
            tcp_pose_in_ee_link,
            current_joints,
            target_tcp_pose_in_robot_base,
        )
    except RuntimeError as exc:
        return PoseJointSolveResult(False, error=str(exc))
    if joints is None:
        return PoseJointSolveResult(False, error="No IK solution")

    # Unwrap each joint to the nearest 2π equivalent — prevents wrist flips
    joints = list(joints)
    for i in range(6):
        diff = joints[i] - current_joints[i]
        joints[i] -= 2.0 * math.pi * round(diff / (2.0 * math.pi))

    return PoseJointSolveResult(True, joints=joints)


def wait_arm_move_completed(rob: Any, target_joints: Sequence[float]) -> bool:
    """Wait for the arm motion to complete and verify the final state."""
    start_time = time.time()
    target_values = tuple(float(value) for value in target_joints)

    while True:
        current_angles = rob.getj()
        if current_angles is None:
            if time.time() - start_time >= _ARM_REACHED_TIMEOUT_S:
                return False
            time.sleep(_ARM_REACHED_POLL_S)
            continue

        current_values = tuple(float(value) for value in current_angles)
        if len(current_values) != len(target_values):
            raise ValueError("Joint count mismatch between robot feedback and target")
        angle_errors = [
            abs(current - target)
            for current, target in zip(current_values, target_values)
        ]
        if all(error <= _ARM_REACHED_TOLERANCE_RAD for error in angle_errors):
            return True

        if time.time() - start_time >= _ARM_REACHED_TIMEOUT_S:
            return False
        time.sleep(_ARM_REACHED_POLL_S)


def move_to_tcp_pose(
    rob: Any,
    tcp_pose_in_ee_link: Sequence[float],
    target_tcp_pose_in_robot_base: Sequence[float],
    label: str,
    *,
    arm_acc: float = 0.8,
    arm_vel: float = 0.8,
) -> bool:
    """Move the robot to a desired TCP pose via joint-space move (shortest path)."""
    solve_result = solve_pose_joints(
        rob,
        tcp_pose_in_ee_link,
        target_tcp_pose_in_robot_base,
    )
    if not solve_result.success or solve_result.joints is None:
        raise RuntimeError(solve_result.error or f"No IK solution for {label}")

    # Joint-space move with unwrapped IK (shortest path per joint)
    rob.movej(solve_result.joints, acc=arm_acc, vel=arm_vel, wait=False)
    return wait_arm_move_completed(rob, solve_result.joints)
    return True
