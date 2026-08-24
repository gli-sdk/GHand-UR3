#!/usr/bin/env python3
"""
Shared PyBullet kinematics for UR3 + G5 using the standard URDF.

Lazily loads the URDF once and caches the PyBullet state.
"""

import numpy as np
import pybullet as p
from pathlib import Path
import math


def resolve_default_model_path() -> Path:
    """Return the packaged UR3 + G5 URDF path."""
    return Path(__file__).resolve().parents[4] / "URDF" / "ur3_g5" / "ur3_g5.urdf"


_URDF_PATH = str(resolve_default_model_path())

_pb_client = None
_robot_id = None
_num_joints = None
_link_index = {}
_ur3_joint_indices = []
_movable_joint_indices = []
_sphere_idx = -1
_ee_idx = -1

LITTLE_FINGER_REFERENCE_LINK = "g5_LF-MCP"
THUMB_REFERENCE_LINK = "g5_TH-Rotation"
JOINT_LIMIT_RAD = math.pi

IK_REFERENCE_JOINTS_DEG = [
    [-3.49, -16.89, 59.18, -136.20, 2.88, -24.0],
    [-2.45, -16.92, 59.39, -137.72, 3.31, -24.89],
    [0.0, -90.0, 90.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [90.0, -90.0, 90.0, 0.0, 0.0, 0.0],
    [-90.0, -90.0, 90.0, 0.0, 0.0, 0.0],
]


def _is_single_rest_pose(rest_poses):
    rest = np.asarray(rest_poses, dtype=float)
    return rest.shape == (6,)


def _ensure_loaded():
    """Lazy-load URDF into PyBullet DIRECT."""
    global _pb_client, _robot_id, _num_joints, _link_index
    global _ur3_joint_indices, _movable_joint_indices, _sphere_idx, _ee_idx

    if _robot_id is not None:
        return

    _pb_client = p.connect(p.DIRECT)
    _robot_id = p.loadURDF(_URDF_PATH, useFixedBase=True)
    _num_joints = p.getNumJoints(_robot_id)

    _link_index.clear()
    _ur3_joint_indices.clear()
    _movable_joint_indices.clear()
    for i in range(_num_joints):
        info = p.getJointInfo(_robot_id, i)
        name = info[12].decode("utf-8")
        joint_type = info[2]
        _link_index[name] = i
        if joint_type != p.JOINT_FIXED:
            _movable_joint_indices.append(i)
        if joint_type == p.JOINT_REVOLUTE and len(_ur3_joint_indices) < 6:
            _ur3_joint_indices.append(i)

    _sphere_idx = _link_index["g5_palm_sphere"]
    _ee_idx = _link_index["ee_link"]

    # zero everything
    for i in range(_num_joints):
        p.resetJointState(_robot_id, i, 0.0)


def _matrix_to_quaternion(R):
    """3x3 rotation matrix -> [qx, qy, qz, qw]."""
    m00, m01, m02 = R[0]
    m10, m11, m12 = R[1]
    m20, m21, m22 = R[2]
    tr = m00 + m11 + m22
    if tr > 0:
        S = np.sqrt(tr + 1.0) * 2
        qw = 0.25 * S
        qx = (m21 - m12) / S
        qy = (m02 - m20) / S
        qz = (m10 - m01) / S
    elif (m00 > m11) and (m00 > m22):
        S = np.sqrt(1.0 + m00 - m11 - m22) * 2
        qw = (m21 - m12) / S
        qx = 0.25 * S
        qy = (m01 + m10) / S
        qz = (m02 + m20) / S
    elif m11 > m22:
        S = np.sqrt(1.0 + m11 - m00 - m22) * 2
        qw = (m02 - m20) / S
        qx = (m01 + m10) / S
        qy = 0.25 * S
        qz = (m12 + m21) / S
    else:
        S = np.sqrt(1.0 + m22 - m00 - m11) * 2
        qw = (m10 - m01) / S
        qx = (m02 + m20) / S
        qy = (m12 + m21) / S
        qz = 0.25 * S
    return np.array([qx, qy, qz, qw])


def _set_ur3_joints(q):
    """Set the 6 UR3 revolute joints."""
    _ensure_loaded()
    for idx, j_idx in enumerate(_ur3_joint_indices):
        p.resetJointState(_robot_id, j_idx, q[idx])


def _full_rest_pose(rest):
    """Build restPoses in PyBullet IK's movable-DOF order."""
    _ensure_loaded()
    rest = np.asarray(rest, dtype=float)
    if rest.shape != (6,):
        raise ValueError("rest pose must contain 6 UR3 joint angles")

    ur3_by_joint_index = {joint_idx: rest[idx] for idx, joint_idx in enumerate(_ur3_joint_indices)}
    return [float(ur3_by_joint_index.get(joint_idx, 0.0)) for joint_idx in _movable_joint_indices]


def _extract_ur3_joints(ik_joints):
    """Extract the 6 UR3 angles from PyBullet IK's movable-DOF array."""
    _ensure_loaded()
    dof_by_joint_index = {joint_idx: idx for idx, joint_idx in enumerate(_movable_joint_indices)}
    return tuple(ik_joints[dof_by_joint_index[joint_idx]] for joint_idx in _ur3_joint_indices)


def matrix_from_rotation_vector_pose(target_pose):
    """Convert UR/URX pose [x, y, z, rx, ry, rz] to a 4x4 matrix."""
    if len(target_pose) != 6:
        raise ValueError("target_pose must contain 6 values: [x, y, z, rx, ry, rz]")

    x, y, z, rx, ry, rz = [float(value) for value in target_pose]
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    transform = np.eye(4)
    transform[:3, 3] = [x, y, z]

    if theta < 1e-12:
        return transform

    ux, uy, uz = rx / theta, ry / theta, rz / theta
    c = math.cos(theta)
    s = math.sin(theta)
    one_minus_c = 1.0 - c
    transform[:3, :3] = np.array([
        [ux * ux * one_minus_c + c, ux * uy * one_minus_c - uz * s, ux * uz * one_minus_c + uy * s],
        [uy * ux * one_minus_c + uz * s, uy * uy * one_minus_c + c, uy * uz * one_minus_c - ux * s],
        [uz * ux * one_minus_c - uy * s, uz * uy * one_minus_c + ux * s, uz * uz * one_minus_c + c],
    ])
    return transform


def inverse_transform(transform):
    """Invert a 4x4 rigid transform."""
    rotation = transform[:3, :3]
    translation = transform[:3, 3]
    inverse = np.eye(4)
    inverse[:3, :3] = rotation.T
    inverse[:3, 3] = -(rotation.T @ translation)
    return inverse


def ik_seed_joints(current_joints):
    seeds = [tuple(float(value) for value in current_joints)]
    seeds.extend(tuple(math.radians(value) for value in joints_deg) for joints_deg in IK_REFERENCE_JOINTS_DEG)
    return seeds


def normalize_joint_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def normalize_joint_solution(joints):
    normalized = tuple(normalize_joint_angle(value) for value in joints)
    if any(value < -JOINT_LIMIT_RAD or value > JOINT_LIMIT_RAD for value in normalized):
        raise ValueError("normalized joint angle outside [-pi, pi]")
    return normalized


def normalize_joint_solutions(solutions):
    normalized_solutions = []
    seen = set()
    for solution in solutions:
        normalized = normalize_joint_solution(solution)
        key = tuple(round(value, 8) for value in normalized)
        if key not in seen:
            seen.add(key)
            normalized_solutions.append(normalized)
    return normalized_solutions


def tcp_forward_kinematics(q):
    """
    Forward kinematics: UR3 joint angles -> TCP pose.

    Parameters
    ----------
    q : array-like (6,) in radians

    Returns
    -------
    pos : ndarray (3,)
    orn : ndarray (4,)  quaternion [x, y, z, w]
    T : ndarray (4, 4)  homogeneous matrix
    """
    q = np.asarray(q, dtype=float)
    if q.shape != (6,):
        raise ValueError("q must be a 6-element array")

    _set_ur3_joints(q)
    state = p.getLinkState(_robot_id, _sphere_idx)
    pos = np.array(state[0])
    orn = np.array(state[1])

    T = np.eye(4)
    T[:3, 3] = pos
    # quaternion to rotation matrix
    x, y, z, w = orn
    T[:3, :3] = np.array([
        [1 - 2 * (y ** 2 + z ** 2), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x ** 2 + z ** 2), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x ** 2 + y ** 2)],
    ])
    return pos, orn, T


def link_forward_kinematics(link_name, q):
    """
    Forward kinematics: UR3 joint angles -> arbitrary link pose.

    Returns position, quaternion [x, y, z, w], and a 4x4 homogeneous matrix
    in the physical robot base frame.
    """
    q = np.asarray(q, dtype=float)
    if q.shape != (6,):
        raise ValueError("q must be a 6-element array")

    _ensure_loaded()
    if link_name not in _link_index:
        raise ValueError(f"Unknown link_name: {link_name}")

    _set_ur3_joints(q)
    state = p.getLinkState(_robot_id, _link_index[link_name])
    pos = np.array(state[0])
    orn = np.array(state[1])

    T = np.eye(4)
    T[:3, 3] = pos
    x, y, z, w = orn
    T[:3, :3] = np.array([
        [1 - 2 * (y ** 2 + z ** 2), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x ** 2 + z ** 2), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x ** 2 + y ** 2)],
    ])
    return pos, orn, T


def tcp_inverse_kinematics(target_pose, rest_poses=None, max_attempts=None):
    """
    Inverse kinematics: TCP target pose -> UR3 joint angles.

    Uses PyBullet's numerical IK on the actual URDF.  Because it is
    numerical, only a subset of possible solutions is returned (not the
    full analytic 8-solution set).

    Parameters
    ----------
    target_pose : ndarray (4, 4)
        Homogeneous transform of TCP target in physical robot base frame.
    rest_poses : list of 6-float, optional
        Initial guess(es). If None, uses [0, -pi/2, pi/2, 0, 0, 0].
    max_attempts : int
        Number of restarts with perturbed initial guesses.

    Returns
    -------
    solutions : list of tuples
        Each tuple has 6 joint angles (rad). May be empty.
    """
    if target_pose.shape != (4, 4):
        raise ValueError("target_pose must be a 4x4 numpy array")

    _ensure_loaded()

    target_pos = target_pose[:3, 3].tolist()
    target_orn = _matrix_to_quaternion(target_pose[:3, :3]).tolist()

    if rest_poses is None:
        rest_poses = [
            [0.0, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [-np.pi / 2, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            [np.pi / 2, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            # User-provided reference pose for similar workspace positions
            np.deg2rad([-2.45, -16.92, 59.39, -137.72, 3.31, -24.89]).tolist(),
        ]
    elif _is_single_rest_pose(rest_poses):
        rest_poses = [rest_poses]

    solutions = []
    seen = set()

    for rest in (rest_poses if max_attempts is None else rest_poses[:max_attempts]):
        # Reset joints to the rest pose so PyBullet starts from the intended guess
        _set_ur3_joints(rest)

        full_rest = _full_rest_pose(rest)

        sol = p.calculateInverseKinematics(
            _robot_id,
            _sphere_idx,
            targetPosition=target_pos,
            targetOrientation=target_orn,
            restPoses=full_rest,
            maxNumIterations=1000,
            residualThreshold=1e-5,
        )

        q = _extract_ur3_joints(sol)
        # Verify
        _set_ur3_joints(q)
        state = p.getLinkState(_robot_id, _sphere_idx)
        err = np.linalg.norm(np.array(state[0]) - target_pos)
        if err < 1e-3:
            key = tuple(np.round(q, 5))
            if key not in seen:
                seen.add(key)
                solutions.append(q)

    return solutions


def link_inverse_kinematics(link_name, target_pose, rest_poses=None, max_attempts=None):
    """
    Inverse kinematics for an arbitrary URDF link target pose.

    Parameters
    ----------
    link_name : str
        Child link name to move, for example "ee_link".
    target_pose : ndarray (4, 4)
        Homogeneous transform of the link target in physical robot base frame.
    rest_poses : list of 6-float, optional
        Initial guess(es).
    max_attempts : int, optional
        Limit number of rest poses attempted.
    """
    if target_pose.shape != (4, 4):
        raise ValueError("target_pose must be a 4x4 numpy array")

    _ensure_loaded()
    if link_name not in _link_index:
        raise ValueError(f"Unknown link_name: {link_name}")

    target_link_idx = _link_index[link_name]
    target_pos = target_pose[:3, 3].tolist()
    target_orn = _matrix_to_quaternion(target_pose[:3, :3]).tolist()

    if rest_poses is None:
        rest_poses = [
            [0.0, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [-np.pi / 2, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            [np.pi / 2, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            np.deg2rad([-2.45, -16.92, 59.39, -137.72, 3.31, -24.89]).tolist(),
        ]
    elif _is_single_rest_pose(rest_poses):
        rest_poses = [rest_poses]

    solutions = []
    seen = set()

    for rest in (rest_poses if max_attempts is None else rest_poses[:max_attempts]):
        _set_ur3_joints(rest)

        full_rest = _full_rest_pose(rest)

        sol = p.calculateInverseKinematics(
            _robot_id,
            target_link_idx,
            targetPosition=target_pos,
            targetOrientation=target_orn,
            restPoses=full_rest,
            maxNumIterations=1000,
            residualThreshold=1e-5,
        )

        q = _extract_ur3_joints(sol)
        _set_ur3_joints(q)
        state = p.getLinkState(_robot_id, target_link_idx)
        err = np.linalg.norm(np.array(state[0]) - target_pos)
        if err < 1e-3:
            key = tuple(np.round(q, 5))
            if key not in seen:
                seen.add(key)
                solutions.append(q)

    return solutions


def tcp_position_only_ik(target_position, rest_poses=None):
    """
    Position-only IK: no orientation constraint.

    Uses PyBullet calculateInverseKinematics with only targetPosition.
    The resulting TCP orientation is whatever the solver converges to.

    Parameters
    ----------
    target_position : array-like (3,)
    rest_poses : list of 6-float, optional
        Initial guess(es). If None, uses the default list.

    Returns
    -------
    solutions : list of tuples
        Each tuple has 6 joint angles (rad). May be empty.
    """
    target_position = np.asarray(target_position, dtype=float)
    if target_position.shape != (3,):
        raise ValueError("target_position must be a 3-element array")

    _ensure_loaded()
    target_pos = target_position.tolist()

    if rest_poses is None:
        rest_poses = [
            [0.0, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [-np.pi / 2, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            [np.pi / 2, -np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0],
            np.deg2rad([-2.45, -16.92, 59.39, -137.72, 3.31, -24.89]).tolist(),
        ]
    elif _is_single_rest_pose(rest_poses):
        rest_poses = [rest_poses]

    solutions = []
    seen = set()

    for rest in rest_poses:
        _set_ur3_joints(rest)

        full_rest = _full_rest_pose(rest)

        sol = p.calculateInverseKinematics(
            _robot_id,
            _sphere_idx,
            targetPosition=target_pos,
            restPoses=full_rest,
            maxNumIterations=1000,
            residualThreshold=1e-5,
        )

        q = _extract_ur3_joints(sol)
        _set_ur3_joints(q)
        state = p.getLinkState(_robot_id, _sphere_idx)
        err = np.linalg.norm(np.array(state[0]) - target_pos)
        if err < 1e-3:
            key = tuple(np.round(q, 5))
            if key not in seen:
                seen.add(key)
                solutions.append(q)

    return solutions


def select_closest_solution(solutions, reference_joints):
    """
    Pick the IK solution closest to a reference joint pose.

    Joint angles are compared with wrap-around distance so that +pi and -pi
    are treated as neighbouring values.
    """
    if not solutions:
        return None, -1

    reference = np.asarray(reference_joints, dtype=float)
    if reference.shape != (6,):
        raise ValueError("reference_joints must contain 6 joint angles")

    distances = []
    for solution in solutions:
        q = np.asarray(solution, dtype=float)
        if q.shape != (6,):
            raise ValueError("each IK solution must contain 6 joint angles")
        wrapped_delta = (q - reference + np.pi) % (2 * np.pi) - np.pi
        distances.append(np.linalg.norm(wrapped_delta))

    best_index = int(np.argmin(distances))
    return solutions[best_index], best_index


def thumb_position_deltas_in_base(joints):
    _, _, little_transform = link_forward_kinematics(LITTLE_FINGER_REFERENCE_LINK, joints)
    _, _, thumb_transform = link_forward_kinematics(THUMB_REFERENCE_LINK, joints)
    return (
        float(thumb_transform[0, 3] - little_transform[0, 3]),
        float(thumb_transform[2, 3] - little_transform[2, 3]),
    )


def hand_orientation_matches(joints):
    thumb_x_delta, thumb_z_delta = thumb_position_deltas_in_base(joints)
    return thumb_x_delta > 0.0 or thumb_z_delta > 0.0


def select_solution_with_hand_orientation(solutions, reference_joints):
    solutions = normalize_joint_solutions(solutions)
    reference_joints = normalize_joint_solution(reference_joints)
    z_preferred_solutions = []
    x_preferred_solutions = []
    for solution in solutions:
        thumb_x_delta, thumb_z_delta = thumb_position_deltas_in_base(solution)
        if thumb_z_delta > 0.0:
            z_preferred_solutions.append(solution)
        if thumb_x_delta > 0.0:
            x_preferred_solutions.append(solution)

    if z_preferred_solutions:
        candidate_solutions = z_preferred_solutions
        preference_name = "thumb_z > little_z"
    elif x_preferred_solutions:
        candidate_solutions = x_preferred_solutions
        preference_name = "thumb_x > little_x"
    else:
        candidate_solutions = solutions
        preference_name = "none"

    best_joints, best_index = select_closest_solution(candidate_solutions, reference_joints)
    if best_joints is None:
        return None, -1, 0, 0, preference_name

    original_index = solutions.index(best_joints)
    return best_joints, original_index, len(z_preferred_solutions), len(x_preferred_solutions), preference_name


def solve_target_pose_joints(tcp_pose, target_tcp_pose, current_joints):
    """
    Solve UR3 joint angles from an explicit TCP definition and target pose.

    Parameters
    ----------
    tcp_pose : sequence of 6 floats
        TCP pose relative to the IK reference link (ee_link / G5 mount frame),
        formatted as [x, y, z, rx, ry, rz].
    target_tcp_pose : sequence of 6 floats
        Desired TCP pose in the physical robot base frame, formatted as
        [target_x, target_y, target_z, target_rx, target_ry, target_rz].
    current_joints : sequence of 6 floats
        Current UR3 joint angles in radians. Used as the preferred IK seed and
        to choose the nearest solution.
    """
    current_joints = tuple(float(value) for value in current_joints)
    if len(current_joints) != 6:
        raise ValueError("current_joints must contain 6 joint angles")

    tcp_matrix = matrix_from_rotation_vector_pose(tcp_pose)
    target_tcp_matrix = matrix_from_rotation_vector_pose(target_tcp_pose)
    target_reference_matrix = target_tcp_matrix @ inverse_transform(tcp_matrix)

    solutions = link_inverse_kinematics("ee_link", target_reference_matrix, rest_poses=ik_seed_joints(current_joints))
    if not solutions:
        print("ERROR: No IK solution found for target_tcp_pose with the given tcp_pose")
        return None

    best_joints, best_index, z_count, x_count, preference_name = select_solution_with_hand_orientation(
        solutions,
        current_joints,
    )
    if best_joints is None:
        print("ERROR: No IK solution found for target_tcp_pose with the given tcp_pose")
        return None
    print()
    print(f"IK candidates satisfying thumb_z > little_z: {z_count}/{len(solutions)}")
    print(f"IK candidates satisfying thumb_x > little_x: {x_count}/{len(solutions)}")
    print(f"Hand-orientation preference used: {preference_name}")
    print(f"Selected IK solution #{best_index + 1}/{len(solutions)}")
    return best_joints
