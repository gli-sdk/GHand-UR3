"""Workspace scanning helpers for the UR3 + G5 hand setup."""

from __future__ import annotations

from dataclasses import dataclass
import csv
import math
from pathlib import Path
from typing import Callable, Iterable, Literal, Sequence

from .ur3_g5_kinematics import tcp_position_only_ik

ScanMode = Literal["position", "pose"]
Position = tuple[float, float, float]
Pose6 = tuple[float, float, float, float, float, float]
JointSolution = tuple[float, float, float, float, float, float]


@dataclass(frozen=True)
class ScanBounds:
    """Inclusive Cartesian scan bounds in robot base metres."""

    x: tuple[float, float]
    y: tuple[float, float]
    z: tuple[float, float]
    step: float


@dataclass(frozen=True)
class WorkspaceScanConfig:
    """Configuration for workspace reachability sampling."""

    bounds: ScanBounds
    mode: ScanMode = "pose"
    orientation: tuple[float, float, float] | None = None
    tcp_pose_in_ee_link: Pose6 | None = None
    current_joints: JointSolution | None = None


@dataclass(frozen=True)
class ScanSample:
    """One sampled workspace point and its optional IK solution."""

    position: Position
    pose: Pose6 | None
    reachable: bool
    joint_solution: JointSolution | None
    error: str = ""

    def distance_to(self, position: Sequence[float]) -> float:
        target = _position_tuple(position)
        return math.dist(self.position, target)


PositionSolver = Callable[[Position], Sequence[Sequence[float]]]
PoseSolver = Callable[[Sequence[float], Sequence[float]], Sequence[float]]


def _axis_values(axis_range: tuple[float, float], step: float) -> list[float]:
    if step <= 0.0:
        raise ValueError("step must be positive")

    start, stop = axis_range
    if stop < start:
        raise ValueError("axis stop must be greater than or equal to start")

    values = []
    current = start
    tolerance = step * 1e-9
    while current <= stop + tolerance:
        values.append(round(current, 10))
        current += step
    if values[-1] < stop - tolerance:
        values.append(round(stop, 10))
    return values


def _position_tuple(position: Sequence[float]) -> Position:
    if len(position) != 3:
        raise ValueError("position must contain 3 values")
    return (float(position[0]), float(position[1]), float(position[2]))


def _joint_solution_tuple(solution: Sequence[float]) -> JointSolution:
    if len(solution) != 6:
        raise ValueError("joint solution must contain 6 values")
    return tuple(float(value) for value in solution)  # type: ignore[return-value]


def iter_grid_positions(bounds: ScanBounds) -> Iterable[Position]:
    """Yield scan positions in deterministic x, y, z order."""

    for x in _axis_values(bounds.x, bounds.step):
        for y in _axis_values(bounds.y, bounds.step):
            for z in _axis_values(bounds.z, bounds.step):
                yield (x, y, z)


def scan_workspace(
    config: WorkspaceScanConfig,
    *,
    position_solver: PositionSolver | None = None,
    pose_solver: PoseSolver | None = None,
) -> list[ScanSample]:
    """Scan workspace points and mark which samples have IK solutions."""

    if config.mode == "position":
        return _scan_position_workspace(config, position_solver or tcp_position_only_ik)
    if config.mode == "pose":
        if pose_solver is None:
            raise ValueError("pose_solver is required for pose mode")
        return _scan_pose_workspace(config, pose_solver)
    raise ValueError(f"unknown scan mode: {config.mode}")


def _scan_position_workspace(
    config: WorkspaceScanConfig,
    position_solver: PositionSolver,
) -> list[ScanSample]:
    samples: list[ScanSample] = []
    for position in iter_grid_positions(config.bounds):
        try:
            solutions = position_solver(position)
            joint_solution = _joint_solution_tuple(solutions[0]) if solutions else None
            samples.append(
                ScanSample(
                    position=position,
                    pose=None,
                    reachable=joint_solution is not None,
                    joint_solution=joint_solution,
                )
            )
        except Exception as exc:  # pragma: no cover - solver-specific diagnostics
            samples.append(ScanSample(position=position, pose=None, reachable=False, joint_solution=None, error=str(exc)))
    return samples


def _scan_pose_workspace(
    config: WorkspaceScanConfig,
    pose_solver: PoseSolver,
) -> list[ScanSample]:
    if config.orientation is None:
        raise ValueError("orientation is required for pose mode")
    if config.current_joints is None:
        raise ValueError("current_joints is required for pose mode")

    current_joints = _joint_solution_tuple(config.current_joints)
    rx, ry, rz = (float(value) for value in config.orientation)
    samples: list[ScanSample] = []
    for position in iter_grid_positions(config.bounds):
        pose: Pose6 = (position[0], position[1], position[2], rx, ry, rz)
        try:
            solution = pose_solver(pose, current_joints)
            samples.append(
                ScanSample(
                    position=position,
                    pose=pose,
                    reachable=True,
                    joint_solution=_joint_solution_tuple(solution),
                )
            )
        except Exception as exc:
            samples.append(ScanSample(position=position, pose=pose, reachable=False, joint_solution=None, error=str(exc)))
    return samples


def find_nearest_reachable_sample(
    target_position: Sequence[float],
    samples: Iterable[ScanSample],
) -> ScanSample | None:
    """Return the reachable sample nearest to target_position."""

    reachable_samples = [sample for sample in samples if sample.reachable]
    if not reachable_samples:
        return None
    return min(reachable_samples, key=lambda sample: sample.distance_to(target_position))


def write_scan_csv(samples: Iterable[ScanSample], csv_path: Path) -> None:
    """Write scan samples in a format suitable for later nearest-point lookup."""

    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(
            [
                "x",
                "y",
                "z",
                "rx",
                "ry",
                "rz",
                "reachable",
                "q1",
                "q2",
                "q3",
                "q4",
                "q5",
                "q6",
                "error",
            ]
        )
        for sample in samples:
            rx, ry, rz = sample.pose[3:] if sample.pose else ("", "", "")
            joints = sample.joint_solution or ("", "", "", "", "", "")
            writer.writerow(
                [
                    *sample.position,
                    rx,
                    ry,
                    rz,
                    int(sample.reachable),
                    *joints,
                    sample.error,
                ]
            )


def workspace_summary(samples: Sequence[ScanSample]) -> dict[str, int | float]:
    """Return simple scan counts for CLI reporting."""

    total = len(samples)
    reachable = sum(1 for sample in samples if sample.reachable)
    return {
        "total": total,
        "reachable": reachable,
        "unreachable": total - reachable,
        "reachable_ratio": reachable / total if total else 0.0,
    }
