"""保留的 G5 URDF IK 实机运动示例；从仓库根目录运行，需安装旧 Python 包依赖。
Lite1 固定点循环使用 lite1_pick_place.py，不使用本示例中的硬编码目标。

UR 机械臂 TCP 目标位姿运动示例
=============================
根据目标 TCP 位姿和当前 TCP 定义，通过 URDF IK 求解六轴关节角，
再使用 urx movej() 控制机械臂运动。

运行方式:
    python examples/basic/arm_move.py

注意:
    - 确保机械臂已上电并处于远程控制模式
    - 确保机械臂 IP 地址正确
"""

# Fix math3d 3.2.0 compatibility with Python 3.10+ (collections.Iterable was removed)
import collections
import collections.abc
if not hasattr(collections, "Iterable"):
    collections.Iterable = collections.abc.Iterable # type: ignore #ignore
import math
import time

import urx
from ur3_ghand.arm.urdf_kinematics.ur3_g5_kinematics import solve_target_pose_joints

Matrix = list[list[float]]
Vector = tuple[float, float, float]
UR_ROBOT_IP = "192.168.1.101"  # 根据实际情况修改


def rotation_vector_from_matrix(transform: Matrix) -> Vector:
    r00, r01, r02 = transform[0][0], transform[0][1], transform[0][2]
    r10, r11, r12 = transform[1][0], transform[1][1], transform[1][2]
    r20, r21, r22 = transform[2][0], transform[2][1], transform[2][2]
    cos_angle = max(-1.0, min(1.0, (r00 + r11 + r22 - 1.0) / 2.0))
    angle = math.acos(cos_angle)

    if abs(angle) < 1e-12:
        return (0.0, 0.0, 0.0)

    if abs(math.pi - angle) < 1e-8:
        xx = max(0.0, (r00 + 1.0) / 2.0)
        yy = max(0.0, (r11 + 1.0) / 2.0)
        zz = max(0.0, (r22 + 1.0) / 2.0)
        xy = (r01 + r10) / 4.0
        xz = (r02 + r20) / 4.0
        yz = (r12 + r21) / 4.0

        if xx >= yy and xx >= zz:
            x = math.sqrt(xx)
            y = xy / x if x > 1e-12 else 0.0
            z = xz / x if x > 1e-12 else 0.0
        elif yy >= zz:
            y = math.sqrt(yy)
            x = xy / y if y > 1e-12 else 0.0
            z = yz / y if y > 1e-12 else 0.0
        else:
            z = math.sqrt(zz)
            x = xz / z if z > 1e-12 else 0.0
            y = yz / z if z > 1e-12 else 0.0
        return (x * angle, y * angle, z * angle)

    scale = angle / (2.0 * math.sin(angle))
    return (
        (r21 - r12) * scale,
        (r02 - r20) * scale,
        (r10 - r01) * scale,
    )
def movel_parameter_from_matrix(transform: Matrix) -> list:
    x, y, z = transform[0][3], transform[1][3], transform[2][3]
    rx, ry, rz = rotation_vector_from_matrix(transform)
    return [x, y, z, rx, ry, rz]


def main():
    
    rob = urx.Robot(UR_ROBOT_IP, use_rt=False)
    print("机械臂连接成功")
    
    # Target TCP matrix copied from visual.py. After adding physical_base_link to
    # the URDF root, PyBullet IK uses the same physical robot base frame directly.
    target_tcp_pose_in_robot_base =[]
    grab_flag =1 #1->bottle,2->orange
    if grab_flag == 1:
        target_tcp_pose_in_robot_base = [-0.461957, -0.284314, 0.097602, 1.141179, -1.181686, 1.205539]
    elif grab_flag == 2:
        target_tcp_pose_in_robot_base = [0.003218, -0.563479, 0.077404, 2.273429, -0.545369, -0.539320]

    # TCP offset from the IK reference link ee_link/G5 mount frame to g5_palm_sphere.
    tcp_pose_in_ee_link = [0.110000, 0.012500, -0.021651, 1.583515, 0.914243, 1.583515]#[x,y,z,rx,ry,rz]
    print("target_tcp_pose_in_robot_base:", [round(value, 6) for value in target_tcp_pose_in_robot_base])
    print("tcp_pose_in_ee_link:", [round(value, 6) for value in tcp_pose_in_ee_link])

    current_joints = rob.getj()
    target_joints = solve_target_pose_joints(tcp_pose_in_ee_link, target_tcp_pose_in_robot_base, current_joints)
    if target_joints is None:
        print("No reachable target joints. Stop before movej().")
        return
    print("target_joints(rad):", [round(value, 6) for value in target_joints])
    print("target_joints(deg):", [round(math.degrees(value), 3) for value in target_joints])

    # 先只求解和打印关节角。确认安全后再取消下一行注释执行运动。
    rob.movej(target_joints, acc=0.2, vel=0.2, wait=True)
    
    
    # 关闭连接
    time.sleep(15)
    rob.close()
    print("\n机械臂连接已关闭")


if __name__ == "__main__":
    main()
