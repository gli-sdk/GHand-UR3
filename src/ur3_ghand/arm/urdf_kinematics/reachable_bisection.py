"""Line bisection helpers for finding a nearby reachable TCP pose."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable, Sequence

Pose6 = tuple[float, float, float, float, float, float]
Position = tuple[float, float, float]
JointSolution = tuple[float, float, float, float, float, float]
DEFAULT_REACHABLE_ANCHOR_XYZ: Position = (0.012500, -0.304250, 0.672499)


@dataclass(frozen=True)
class ReachabilityResult:
    """Result returned by a reachability checker."""

    reachable: bool
    joint_solution: JointSolution | None = None
    error: str = ""


@dataclass(frozen=True)
class BisectionResult:
    """Nearest reachable pose found along the anchor-to-target line."""

    pose: Pose6
    joint_solution: JointSolution | None
    distance_to_target: float
    iterations: int


ReachabilityChecker = Callable[[Pose6], ReachabilityResult]
IkSolver = Callable[[Pose6, JointSolution], Sequence[float] | None]
TcpIkSolver = Callable[[Pose6, Pose6, JointSolution], Sequence[float] | None]


def _pose6(pose: Sequence[float], name: str) -> Pose6:
    if len(pose) != 6:
        raise ValueError(f"{name} must contain 6 values: [x, y, z, rx, ry, rz]")
    return tuple(float(value) for value in pose)  # type: ignore[return-value]


def _joint_solution(solution: Sequence[float] | None) -> JointSolution | None:
    if solution is None:
        return None
    if len(solution) != 6:
        raise ValueError("joint_solution must contain 6 values")
    return tuple(float(value) for value in solution)  # type: ignore[return-value]


def make_ik_reachability_checker(
    ik_solver: IkSolver,
    current_joints: Sequence[float],
) -> ReachabilityChecker:
    """Wrap an IK solver as the reachability checker used by bisection."""

    current = _joint_solution(current_joints)
    if current is None:
        raise ValueError("current_joints must contain 6 values")

    def checker(pose: Pose6) -> ReachabilityResult:
        try:
            joints = ik_solver(_pose6(pose, "pose"), current)
        except RuntimeError as exc:
            return ReachabilityResult(False, error=str(exc))
        if joints is None:
            return ReachabilityResult(False, error="No IK solution")
        return ReachabilityResult(True, _joint_solution(joints))

    return checker


def make_tcp_ik_reachability_checker(
    tcp_ik_solver: TcpIkSolver,
    tcp_pose: Sequence[float],
    current_joints: Sequence[float],
) -> ReachabilityChecker:
    """Wrap a TCP-aware IK solver as a bisection reachability checker."""

    tcp = _pose6(tcp_pose, "tcp_pose")

    def ik_solver(target_pose: Pose6, joints: JointSolution) -> Sequence[float] | None:
        return tcp_ik_solver(tcp, target_pose, joints)

    return make_ik_reachability_checker(ik_solver, current_joints)


def _pose_at(anchor: Pose6, target: Pose6, ratio: float) -> Pose6:
    return (
        anchor[0] + (target[0] - anchor[0]) * ratio,
        anchor[1] + (target[1] - anchor[1]) * ratio,
        anchor[2] + (target[2] - anchor[2]) * ratio,
        target[3],
        target[4],
        target[5],
    )


def anchor_pose_from_target_orientation(
    target_pose: Sequence[float],
    anchor_xyz: Sequence[float] = DEFAULT_REACHABLE_ANCHOR_XYZ,
) -> Pose6:
    """Build an anchor pose from a known reachable xyz and target orientation."""

    target = _pose6(target_pose, "target_pose")
    if len(anchor_xyz) != 3:
        raise ValueError("anchor_xyz must contain 3 values")
    return (
        float(anchor_xyz[0]),
        float(anchor_xyz[1]),
        float(anchor_xyz[2]),
        target[3],
        target[4],
        target[5],
    )


def _xyz_distance(a: Pose6, b: Pose6) -> float:
    return math.dist(a[:3], b[:3])


def bisect_reachable_pose(
    target_pose: Sequence[float],
    anchor_pose: Sequence[float] | None,
    is_reachable: ReachabilityChecker,
    *,
    tolerance: float = 0.002,
    max_iterations: int = 30,
) -> BisectionResult:
    """
    Find the nearest reachable pose on the anchor-to-target xyz line.

    The returned pose always keeps target_pose's rx, ry, rz. Only xyz moves
    along the line segment from anchor_pose.xyz toward target_pose.xyz.
    """

    if tolerance <= 0.0:
        raise ValueError("tolerance must be positive")
    if max_iterations < 1:
        raise ValueError("max_iterations must be at least 1")

    target = _pose6(target_pose, "target_pose")
    anchor = anchor_pose_from_target_orientation(target) if anchor_pose is None else _pose6(anchor_pose, "anchor_pose")
    if _xyz_distance(anchor, target) == 0.0:
        raise ValueError("target_pose and anchor_pose must have different xyz")

    target_check = is_reachable(target)
    if target_check.reachable:
        return BisectionResult(
            pose=target,
            joint_solution=_joint_solution(target_check.joint_solution),
            distance_to_target=0.0,
            iterations=0,
        )

    anchor_with_target_orientation = _pose_at(anchor, target, 0.0)
    anchor_check = is_reachable(anchor_with_target_orientation)
    if not anchor_check.reachable:
        raise ValueError("anchor_pose must be reachable when using target orientation")

    low_ratio = 0.0
    high_ratio = 1.0
    best_pose = anchor_with_target_orientation
    best_joints = _joint_solution(anchor_check.joint_solution)
    iterations = 0

    for iterations in range(1, max_iterations + 1):
        mid_ratio = (low_ratio + high_ratio) / 2.0
        mid_pose = _pose_at(anchor, target, mid_ratio)
        check = is_reachable(mid_pose)

        if check.reachable:
            low_ratio = mid_ratio
            best_pose = mid_pose
            best_joints = _joint_solution(check.joint_solution)
        else:
            high_ratio = mid_ratio

        high_pose = _pose_at(anchor, target, high_ratio)
        low_pose = _pose_at(anchor, target, low_ratio)
        if _xyz_distance(high_pose, low_pose) <= tolerance:
            break

    return BisectionResult(
        pose=best_pose,
        joint_solution=best_joints,
        distance_to_target=_xyz_distance(best_pose, target),
        iterations=iterations,
    )
