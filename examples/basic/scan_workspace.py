#!/usr/bin/env python3
"""Legacy G5 / UR3 example. Uses the retained Python package, not the Lite1 C++ bridge.
See README.md#ghand-5 for dependencies and hardware requirements.

Scan UR3 + G5 reachable workspace and save CSV/PNG outputs.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from ur3_ghand.arm.urdf_kinematics.workspace_scan import (
    ScanBounds,
    WorkspaceScanConfig,
    ScanSample,
    find_nearest_reachable_sample,
    scan_workspace,
    workspace_summary,
    write_scan_csv,
)
from ur3_ghand.arm.urdf_kinematics.ur3_g5_kinematics import solve_target_pose_joints


DEFAULT_TCP_POSE_IN_EE_LINK = (0.110000, 0.012500, -0.021651, 1.583515, 0.914243, 1.583515)
DEFAULT_CURRENT_JOINTS_DEG = (88.276, -26.975, 54.443, -158.615, -120.448, -16.409)
DEFAULT_ORIENTATION = (2.273429, -0.545369, -0.539320)


def _float_triplet(values: list[float], name: str) -> tuple[float, float, float]:
    if len(values) != 3:
        raise argparse.ArgumentTypeError(f"{name} requires exactly 3 values")
    return (float(values[0]), float(values[1]), float(values[2]))


def _float_six(values: list[float], name: str) -> tuple[float, float, float, float, float, float]:
    if len(values) != 6:
        raise argparse.ArgumentTypeError(f"{name} requires exactly 6 values")
    return tuple(float(value) for value in values)  # type: ignore[return-value]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("pose", "position"), default="pose")
    parser.add_argument("--x", nargs=2, type=float, default=(-0.45, 0.45), metavar=("MIN", "MAX"))
    parser.add_argument("--y", nargs=2, type=float, default=(-0.55, 0), metavar=("MIN", "MAX"))
    parser.add_argument("--z", nargs=2, type=float, default=(0.02, 0.50), metavar=("MIN", "MAX"))
    parser.add_argument("--step", type=float, default=0.02)
    parser.add_argument("--orientation", nargs=3, type=float, default=DEFAULT_ORIENTATION, metavar=("RX", "RY", "RZ"))
    parser.add_argument("--tcp-pose", nargs=6, type=float, default=DEFAULT_TCP_POSE_IN_EE_LINK)
    parser.add_argument("--current-joints-deg", nargs=6, type=float, default=DEFAULT_CURRENT_JOINTS_DEG)
    parser.add_argument("--out-csv", type=Path, default=ROOT / "outputs" / "workspace_scan.csv")
    parser.add_argument("--out-png", type=Path, default=ROOT / "outputs" / "workspace_scan.png")
    parser.add_argument("--nearest-target", nargs=3, type=float, metavar=("X", "Y", "Z"))
    return parser.parse_args()


def solve_pose_with_default_tcp(tcp_pose):
    def solver(target_pose, current_joints):
        return solve_target_pose_joints(tcp_pose, target_pose, current_joints)

    return solver


def plot_samples(samples: list[ScanSample], png_path: Path) -> None:
    png_path.parent.mkdir(parents=True, exist_ok=True)
    reachable = [sample for sample in samples if sample.reachable]
    unreachable = [sample for sample in samples if not sample.reachable]

    fig = plt.figure(figsize=(9, 7))
    axis = fig.add_subplot(111, projection="3d")
    if unreachable:
        axis.scatter(
            [sample.position[0] for sample in unreachable],
            [sample.position[1] for sample in unreachable],
            [sample.position[2] for sample in unreachable],
            c="#b8b8b8",
            s=8,
            alpha=0.35,
            label="unreachable",
        )
    if reachable:
        axis.scatter(
            [sample.position[0] for sample in reachable],
            [sample.position[1] for sample in reachable],
            [sample.position[2] for sample in reachable],
            c="#1f77b4",
            s=14,
            alpha=0.9,
            label="reachable",
        )

    axis.set_xlabel("x (m)")
    axis.set_ylabel("y (m)")
    axis.set_zlabel("z (m)")
    axis.set_title("UR3 + G5 reachable workspace")
    axis.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(png_path, dpi=160)
    plt.close(fig)


def main() -> int:
    args = parse_args()
    bounds = ScanBounds(x=tuple(args.x), y=tuple(args.y), z=tuple(args.z), step=args.step)
    current_joints = tuple(math.radians(value) for value in args.current_joints_deg)
    config = WorkspaceScanConfig(
        bounds=bounds,
        mode=args.mode,
        orientation=_float_triplet(list(args.orientation), "orientation"),
        tcp_pose_in_ee_link=_float_six(list(args.tcp_pose), "tcp-pose"),
        current_joints=_float_six(list(current_joints), "current-joints-deg"),
    )

    print(f"Scanning workspace in {args.mode!r} mode...")
    samples = scan_workspace(config, pose_solver=solve_pose_with_default_tcp(config.tcp_pose_in_ee_link))
    write_scan_csv(samples, args.out_csv)
    plot_samples(samples, args.out_png)

    summary = workspace_summary(samples)
    print(
        "Scan summary: "
        f"{summary['reachable']}/{summary['total']} reachable "
        f"({summary['reachable_ratio']:.1%})"
    )
    print(f"CSV: {args.out_csv}")
    print(f"PNG: {args.out_png}")

    if args.nearest_target:
        nearest = find_nearest_reachable_sample(args.nearest_target, samples)
        if nearest is None:
            print("Nearest reachable sample: none")
        else:
            print(
                "Nearest reachable sample: "
                f"position={tuple(round(value, 6) for value in nearest.position)}, "
                f"distance={nearest.distance_to(args.nearest_target):.6f} m, "
                f"joints_deg={[round(math.degrees(value), 3) for value in nearest.joint_solution or ()]}"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
