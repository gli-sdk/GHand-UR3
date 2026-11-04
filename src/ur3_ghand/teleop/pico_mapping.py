"""保留的历史纯映射算法；当前无配套遥操执行入口，Lite1 抓放不调用本模块。

PICO 锚点相对增量映射——移植 ghand_r1 PicoR1DualArmIK 的单臂语义。

只在 ``tracking_valid && active(捏 grip)`` 时参与控制：激活瞬间记录手柄位姿
(p_anchor, q_anchor) 与机械臂当前末端 T_anchor_ee；之后每帧
dp_robot = R @ (p - p_anchor)，dr_robot = R @ rotvec(q * q_anchor^-1)，
逐轴死区 + 缩放/增益后 target = anchor_ee ⊞ (dp_robot, dr_robot)。
未激活/丢跟踪/非有限输入 → reset 并返回 None（调用方保持、不回弹）。

纯 numpy，无 pybullet / 无 ghand_r1 依赖。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


# ---- 四元数 / 旋转小工具（约定 [x, y, z, w]）----

def quat_normalize(q) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    n = float(np.linalg.norm(q))
    return q if n == 0.0 else q / n


def quat_conjugate(q) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quat_multiply(a, b) -> np.ndarray:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ])


def quat_to_rotvec(q) -> np.ndarray:
    q = quat_normalize(q)
    w = float(np.clip(q[3], -1.0, 1.0))
    ang = 2.0 * math.acos(w)
    s = math.sqrt(max(0.0, 1.0 - w * w))
    if s < 1e-12 or ang < 1e-12:
        return np.zeros(3)
    return ang * np.asarray(q[:3]) / s


def rotvec_to_matrix(r) -> np.ndarray:
    r = np.asarray(r, dtype=float)
    th = float(np.linalg.norm(r))
    if th < 1e-12:
        return np.eye(3)
    u = r / th
    x, y, z = u
    c, s = math.cos(th), math.sin(th)
    C = 1.0 - c
    return np.array([
        [x * x * C + c, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, y * y * C + c, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, z * z * C + c],
    ])


def matrix_to_quat(R) -> np.ndarray:
    R = np.asarray(R, dtype=float)
    m00, m01, m02 = R[0]
    m10, m11, m12 = R[1]
    m20, m21, m22 = R[2]
    tr = m00 + m11 + m22
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2.0
        q = [(m21 - m12) / S, (m02 - m20) / S, (m10 - m01) / S, 0.25 * S]
    elif (m00 > m11) and (m00 > m22):
        S = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        q = [0.25 * S, (m01 + m10) / S, (m02 + m20) / S, (m21 - m12) / S]
    elif m11 > m22:
        S = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        q = [(m01 + m10) / S, 0.25 * S, (m12 + m21) / S, (m02 - m20) / S]
    else:
        S = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        q = [(m02 + m20) / S, (m12 + m21) / S, 0.25 * S, (m10 - m01) / S]
    return quat_normalize(q)


# ---- 配置与输入状态 ----

@dataclass(frozen=True)
class MapperParams:
    R_pico_to_robot: tuple = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    delta_scale: float = 0.5      # 手柄位移 → 末端位移 缩放
    pos_gain: float = 1.0
    rot_gain: float = 1.0
    deadzone_pos_m: float = 0.005
    deadzone_rot_rad: float = 0.05


@dataclass
class CtrlState:
    """单个手柄一帧。position/xyz、orientation/xyzw 为绝对位姿。"""
    position: tuple | None = None
    orientation: tuple | None = None   # [x, y, z, w]
    grip: float = 0.0
    active: bool = False
    tracking_valid: bool = False

    def valid(self) -> bool:
        return bool(self.tracking_valid and self.position and self.orientation)


# ---- 锚点相对增量映射 ----

class SingleArmMapper:
    def __init__(self, params: MapperParams | None = None):
        self._p = params or MapperParams()
        self._R = np.asarray(self._p.R_pico_to_robot, dtype=float).reshape(3, 3)
        self._active = False
        self._anchor_pico_pos: np.ndarray | None = None
        self._anchor_pico_quat: np.ndarray | None = None
        self._anchor_ee: np.ndarray | None = None   # 4x4

    @property
    def active(self) -> bool:
        return self._active

    def reset(self) -> None:
        self._active = False
        self._anchor_pico_pos = None
        self._anchor_pico_quat = None
        self._anchor_ee = None

    def update(self, ctrl: CtrlState | None,
               current_ee_4x4: np.ndarray) -> np.ndarray | None:
        if ctrl is None or not ctrl.valid() or not ctrl.active:
            self.reset()
            return None
        pos = np.asarray(ctrl.position, dtype=float)
        quat = quat_normalize(ctrl.orientation)
        if not (np.isfinite(pos).all() and np.isfinite(quat).all()):
            self.reset()          # 非有限输入 → 保持
            return None

        if not self._active:      # 激活瞬间记锚点
            self._active = True
            self._anchor_pico_pos = pos.copy()
            self._anchor_pico_quat = quat.copy()
            self._anchor_ee = np.asarray(current_ee_4x4, dtype=float).copy()
            return self._anchor_ee.copy()

        dp_pico = pos - self._anchor_pico_pos
        dq = quat_multiply(quat, quat_conjugate(self._anchor_pico_quat))
        dq = quat_normalize(dq)
        dr_pico = quat_to_rotvec(dq)

        dp_robot = self._R @ dp_pico
        dr_robot = self._R @ dr_pico

        dzp = self._p.deadzone_pos_m
        dzr = self._p.deadzone_rot_rad
        for i in range(3):        # 逐轴死区（与 R1 一致）
            if abs(dp_robot[i]) < dzp:
                dp_robot[i] = 0.0
            else:
                dp_robot[i] -= np.sign(dp_robot[i]) * dzp
            if abs(dr_robot[i]) < dzr:
                dr_robot[i] = 0.0
            else:
                dr_robot[i] -= np.sign(dr_robot[i]) * dzr
        dp_robot *= self._p.delta_scale * self._p.pos_gain
        dr_robot *= self._p.rot_gain

        target = self._anchor_ee.copy()
        target[:3, 3] += dp_robot
        target[:3, :3] = rotvec_to_matrix(dr_robot) @ self._anchor_ee[:3, :3]
        return target
