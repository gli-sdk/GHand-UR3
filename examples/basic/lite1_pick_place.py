"""Teach A; repeatedly pick, lift, lower and release at the same point.

Default: offline path preview. --hand-test adjusts pregrasp and grip without UR3.
--teach prepares the hand, then records A on Enter while the operator teaches UR3.
--open-hand opens to the configured pregrasp pose without connecting UR3.
--execute first returns slowly to A via an overhead approach, then cycles at A.
Uses C++ SDK 3.1.0; --cycles 0 repeats until Ctrl+C.
UR poses are metres + rotation-vector radians, NOT roll/pitch/yaw.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
from lite1_cpp import CppHand, JOINT_LIMITS, finite, validate_hand_config


def validate_config(cfg):
    pose = cfg.get("a_pose")
    if not isinstance(pose, list) or len(pose) != 6 or not all(map(finite, pose)):
        raise ValueError("a_pose: 需要 6 个有限数值；先用 --teach 记录 A 的位置和姿态")
    for key in ("clearance_m", "arm_velocity", "arm_acceleration", "move_timeout_s",
                "hand_timeout_s", "grasp_wait_s"):
        if not finite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f"{key} 必须大于 0")
    validate_hand_config(cfg)


def build_poses(cfg):
    a = list(cfg["a_pose"])
    above_a = list(a)
    above_a[2] += cfg["clearance_m"]
    return a, above_a


def pose_near(actual, target, position_tolerance=0.002):
    if len(actual) != 6 or not all(map(finite, actual)):
        return False
    if math.dist(actual[:3], target[:3]) > position_tolerance:
        return False
    # Compare orientations as quaternions: r and r +/- 2*pi can be equivalent.
    def quaternion(vector):
        angle = math.sqrt(sum(v * v for v in vector))
        scale = math.sin(angle / 2) / angle if angle else 0.5
        return [math.cos(angle / 2)] + [v * scale for v in vector]
    qa, qb = quaternion(actual[3:]), quaternion(target[3:])
    dot = abs(sum(x * y for x, y in zip(qa, qb)))
    return 2 * math.acos(min(1.0, dot)) <= 0.02


def move_arm(robot, target, cfg, check_hand=None):
    if not robot.is_running():
        raise RuntimeError("UR3 已停止或处于保护停机状态")
    if check_hand:
        check_hand()
    robot.movel(target, acc=cfg["arm_acceleration"], vel=cfg["arm_velocity"], wait=False)
    deadline = time.monotonic() + cfg["move_timeout_s"]
    while time.monotonic() < deadline:
        if check_hand:
            check_hand()
        actual = robot.getl(wait=True)
        if not robot.is_running():
            raise RuntimeError("UR3 已停止或处于保护停机状态")
        if pose_near(actual, target) and not robot.is_program_running():
            return
        time.sleep(0.02)
    raise TimeoutError(f"UR3 未在限定时间内到达 {target}")


def prepare_start(robot, hand, cfg):
    """Return locally to taught A, aligning horizontally only at clearance height.

    This is a fixed approach for a clear test area, not obstacle avoidance.
    Never reset a protective stop or resume another running program.
    """
    stage = "启动回位：检查状态"
    try:
        if not robot.is_running():
            raise RuntimeError("UR3 未就绪，请先处理示教器上的停止原因")
        if robot.is_program_running():
            raise RuntimeError("UR3 已有程序运行，无法启动自动回位")
        current = read_pose(robot)
        a, above = build_poses(cfg)
        # Allow local repositioning without removing the workspace boundary.
        if math.dist(current[:3], above[:3]) > .25 or current[2] < a[2] - .01:
            raise RuntimeError(
                "当前位置超出自动回位范围：需在 A 上方 waypoint 的 0.25 m 内，"
                "且高度不低于 A 下方 0.01 m；请先移回测试区域")
        slow = dict(cfg, arm_velocity=min(cfg["arm_velocity"], .03),
                    arm_acceleration=min(cfg["arm_acceleration"], .1))
        print("启动自动回位：预抓张手 → 原地抬高 → 高处对齐 A → 下降到 A；"
              f"速度 {slow['arm_velocity']:g} m/s", flush=True)
        stage = "启动回位：预抓张手"
        hand.move("open")
        if not pose_near(current, a):
            raised = list(current)
            raised[2] = max(current[2], above[2])
            aligned = list(above)
            aligned[2] = raised[2]
            for stage, target in (("启动回位：原地抬高", raised),
                                  ("启动回位：高处对齐 A", aligned),
                                  ("启动回位：下降到 A", a)):
                if pose_near(current, target):
                    continue
                print(stage, flush=True)
                move_arm(robot, target, slow, hand.status)
                current = read_pose(robot)
        print("已到 A，开始同点抓放循环。", flush=True)
    except Exception as exc:
        exc.lite1_stage = stage
        raise


def run_cycle(robot, hand_action, cfg, check_hand=None):
    a, above_a = build_poses(cfg)
    steps = (
        ("移至 A 上方准备", move_arm, (robot, above_a, cfg, check_hand)),
        ("预抓张手回位", hand_action, ("open",)),
        ("下降到 A 抓取位置", move_arm, (robot, a, cfg, check_hand)),
        ("A 点电流抓取", hand_action, ("grasp",)),
        ("抓取后抬升", move_arm, (robot, above_a, cfg, check_hand)),
        ("下降到 A 放置位置", move_arm, (robot, a, cfg, check_hand)),
        ("A 点释放并张手回位", hand_action, ("open",)),
        ("释放后抬升", move_arm, (robot, above_a, cfg, check_hand)),
    )
    for label, action, args in steps:
        try:
            action(*args)
        except Exception as exc:
            exc.lite1_stage = label
            raise


def read_pose(robot):
    # Use the controller's current Cartesian pose; no TCP offset fields needed.
    pose = robot.getl(wait=True)
    if not isinstance(pose, (list, tuple)) or len(pose) != 6 or not all(map(finite, pose)):
        raise RuntimeError("UR3 未返回有效的六维位姿，未记录位置")
    return list(pose)


def cleanup(robot, hand, timeout=1.0):
    # urx send_program()/close() can block after link loss. Bound each attempt
    # independently so a dead arm connection cannot block hand cleanup.
    def attempt(name, action):
        try:
            if action() is False:
                print(f"{name} 返回失败", file=sys.stderr)
        except Exception as exc:
            print(f"{name} 失败：{exc}", file=sys.stderr)

    # Stop the arm immediately and independently of the bounded hand protocol.
    arm_stop = None
    if robot is not None:
        arm_stop = threading.Thread(target=attempt, args=("UR3 stop", robot.stopl), daemon=True)
        arm_stop.start()
    if hand is not None:
        # These methods have their own timeouts. Finish them on the main thread
        # so daemon shutdown cannot strand the bridge before terminate/kill.
        attempt("Lite1 stop", hand.stop)
        attempt("Lite1 close", hand.close)
    if robot is not None:
        arm_stop.join(timeout)
        if arm_stop.is_alive():
            print("UR3 stop 超时，状态未确认；请使用示教器确认设备停止", file=sys.stderr)
        arm_close = threading.Thread(target=attempt, args=("UR3 close", robot.close), daemon=True)
        arm_close.start()
        arm_close.join(timeout)
        if arm_close.is_alive():
            print("UR3 close 超时", file=sys.stderr)


def execute(cfg, cycles, telemetry=None):
    validate_hand_config(cfg, grasp=True)
    if cfg.get("taught_open_angles_deg") != cfg["open_angles_deg"]:
        raise ValueError("预抓手型尚未示教或已改变，请重新 --teach 记录 A")
    from lite1_ur import URRobot
    robot, hand = None, None
    try:
        if telemetry:
            telemetry.event("session", cycles=cycles, config=cfg)
        hand = CppHand(cfg, telemetry=telemetry)
        robot = URRobot(cfg["robot_ip"], use_rt=False)
        prepare_start(robot, hand, cfg)
        count = 0
        while cycles == 0 or count < cycles:
            print(f"第 {count + 1} 轮：A 点抓取 → 抬升 → A 点释放", flush=True)
            run_cycle(robot, hand.move, cfg, hand.status)
            count += 1
            print(f"完整完成：{count}/{cycles if cycles else '持续循环'}", flush=True)
    except BaseException as exc:
        if telemetry:
            telemetry.error("execute", exc)
        raise
    finally:
        cleanup(robot, hand)


def teach(cfg, path):
    validate_hand_config(cfg)
    hand = None
    try:
        hand = CppHand(cfg)
        hand.move("open")
        print("预抓手型已到位并保持。请用示教器调整 UR3 到 A，退出自由驱动后按回车记录。")
        input()
        hand.status()
        from lite1_ur import URRobot
        with URRobot(cfg["robot_ip"], use_rt=False) as robot:
            a = read_pose(robot)
        updated = dict(cfg, a_pose=a,
                       taught_open_angles_deg=dict(cfg["open_angles_deg"]))
        updated.pop("tcp_offset", None)  # Remove the obsolete field from older configs.
        validate_config(updated)
        path.write_text(json.dumps(updated, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        cfg.pop("tcp_offset", None)
        cfg.update(updated)
        print(f"已记录 A 的位置、姿态和示教手型：{path}")
    finally:
        cleanup(None, hand)


def open_hand(cfg):
    validate_hand_config(cfg)
    hand = None
    try:
        hand = CppHand(cfg)
        hand.move("open")
        print("已按 open_angles_deg 张开手；拇指侧摆保持配置角度。")
    finally:
        cleanup(None, hand)


def hand_test(cfg, path):
    hand = None
    try:
        hand = CppHand(cfg)
        print("仅调手，不连接 UR3。可修改配置后再输入命令；每次操作重读配置。")
        while True:
            action = input("p=预抓张手，g=电流抓取，o=释放，s=状态，q=退出 > ").strip().lower()
            if action == "q":
                break
            if action == "s":
                print(json.dumps(hand.status(), ensure_ascii=False, indent=2))
                continue
            if action not in ("p", "g", "o"):
                continue
            try:
                updated = json.loads(path.read_text(encoding="utf-8"))
                validate_hand_config(updated, grasp=action == "g")
            except (ValueError, KeyError) as exc:
                print(f"配置未就绪：{exc}")
                continue
            hand.cfg = updated
            hand.move("grasp" if action == "g" else "open")
    finally:
        cleanup(None, hand)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config/lite1_pick_place.json")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--teach", action="store_true", help="保持预抓手型，按回车记录 A")
    mode.add_argument("--execute", action="store_true", help="先低速自动回到 A，再执行真实抓放")
    mode.add_argument("--open-hand", action="store_true", help="单独张开手，不连接机械臂")
    mode.add_argument("--hand-test", action="store_true", help="只调试手型和电流，不连接 UR3")
    mode.add_argument("--arm-status", action="store_true", help="只读 UR3 当前位姿和运行状态，不连接手")
    mode.add_argument("--status", action="store_true", help="只读 C++ SDK 设备和关节状态")
    parser.add_argument("--hand-log", type=Path, help="执行时记录手部状态到新的 JSONL 文件")
    parser.add_argument("--cycles", type=int, default=1, help="A 点抓放次数；0=持续循环")
    args = parser.parse_args(argv)
    if args.hand_log and not args.execute:
        parser.error("--hand-log 与 --execute 一起使用，复用抓放连接记录手部状态")
    if args.cycles < 0:
        parser.error("--cycles 必须 >= 0")
    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    if args.arm_status:
        from lite1_ur import URRobot
        with URRobot(cfg["robot_ip"], use_rt=False) as robot:
            print(json.dumps({"pose": read_pose(robot), "robot_ready": robot.is_running(),
                              "program_running": robot.is_program_running()}, indent=2))
        return
    if args.status:
        hand = CppHand(cfg)
        try:
            print(json.dumps({"device": hand.identity, "status": hand.status()}, ensure_ascii=False, indent=2))
        finally:
            hand.close()  # No motion/stop commands during a read-only session.
        return
    if args.open_hand:
        open_hand(cfg)
        return
    if args.hand_test:
        hand_test(cfg, args.config)
        return
    if args.teach:
        teach(cfg, args.config)
    validate_config(cfg)
    for name, pose in zip(("A", "A 上方"), build_poses(cfg)):
        print(f"{name}: {[round(v, 6) for v in pose]}")
    print("启动：预抓张手 → 原地抬高 → 高处对齐 A → 低速下降到 A（自动回位）")
    print("路径：A 上方 → 预抓张手 → A 抓取 → A 上方 → A 释放 → A 上方（同一点循环）")
    if args.execute:
        from lite1_telemetry import HandTelemetry
        with HandTelemetry(args.hand_log) as telemetry:
            if args.hand_log:
                print(f"手部状态日志：{args.hand_log.resolve()}", flush=True)
            execute(cfg, args.cycles, telemetry=telemetry)
    elif not args.teach:
        print("离线预览；加 --execute 执行，--cycles 0 持续循环。")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n已中断。执行期间的设备清理结果请查看上方输出。", file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        stage = getattr(exc, "lite1_stage", None)
        prefix = f"错误（阶段：{stage}）" if stage else "错误"
        print(f"{prefix}：{exc}", file=sys.stderr)
        sys.exit(1)
