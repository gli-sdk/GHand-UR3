#!/usr/bin/env python3
"""Legacy G5 / UR3 example. Uses the retained Python package, not the Lite1 C++ bridge.
See README.md#ghand-5 for dependencies and hardware requirements.

Compute G5 palm (g5_palm_sphere) pose in physical robot base frame.

Uses PyBullet + the actual standard URDF so results are consistent
with visualisation and the physical robot.

Usage:
    python ur3_g5_fk.py [q1 q2 q3 q4 q5 q6]

Example:
    python ur3_g5_fk.py 0.0 -1.57 1.57 0.0 0.0 0.0
"""

import sys
import numpy as np
from ur3_ghand.arm.urdf_kinematics.ur3_g5_kinematics import tcp_forward_kinematics


def matrix_to_pose(T):
    """Extract position + RPY from 4x4 matrix."""
    pos = T[:3, 3]
    # RPY (XYZ extrinsic)
    sy = T[0, 2]
    if abs(sy) > 0.99999:
        # Gimbal lock
        rx = 0.0
        rz = np.arctan2(-T[1, 0], T[1, 1])
    else:
        rx = np.arctan2(-T[1, 2], T[2, 2])
        rz = np.arctan2(-T[0, 1], T[0, 0])
    ry = np.arctan2(sy, np.sqrt(T[0, 0]**2 + T[0, 1]**2))
    return pos, np.array([rx, ry, rz])


def compute_g5_palm_in_base(ur3_joints):
    """
    Compute g5_palm_sphere pose in physical robot base frame.

    Parameters
    ----------
    ur3_joints : list or ndarray of 6 floats
        UR3 joint angles in radians [q1, q2, q3, q4, q5, q6]

    Returns
    -------
    pos : ndarray (3,)
        Position [x, y, z] in metres.
    rpy : ndarray (3,)
        Roll-Pitch-Yaw in radians.
    T_palm : ndarray (4, 4)
        Full 4x4 homogeneous transform matrix.
    """
    pos, _, T_palm = tcp_forward_kinematics(ur3_joints)
    rpy = matrix_to_pose(T_palm)[1]
    return pos, rpy, T_palm


def main():
    if len(sys.argv) == 7:
        joints = [float(v) for v in sys.argv[1:7]]
    else:
        # Default home pose
        joints = [0.0, -np.pi/2, np.pi/2, 0.0, 0.0, 0.0]
        print("No joint angles provided, using default home pose.")
        print(f"Usage: python {sys.argv[0]} q1 q2 q3 q4 q5 q6")
        print()

    pos, rpy, T = compute_g5_palm_in_base(joints)

    print("=" * 50)
    print("G5 palm (g5_palm_sphere) in physical robot base frame")
    print("=" * 50)
    print(f"UR3 joints (rad): {np.round(joints, 4)}")
    print(f"Position    (m) : {np.round(pos, 6)}")
    print(f"RPY         (rad): {np.round(rpy, 6)}")
    print(f"RPY         (deg): {np.round(np.degrees(rpy), 2)}")
    print()
    print("4x4 Transform Matrix:")
    for row in T:
        print("  [" + "  ".join(f"{v:10.6f}" for v in row) + " ]")


if __name__ == "__main__":
    main()
