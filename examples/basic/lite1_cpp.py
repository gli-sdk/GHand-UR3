"""Lite1 手部会话：POSITION 预抓/释放，CUSTOM 抓取（AA 位置保持、五个屈曲关节电流目标）。
位置模式电流为上限；电流模式没有独立的闭合速度设定。状态检查失败会抛出异常，
不自动清错或重连；可选遥测复用同一连接。SDK Stop 表示停止并保持，不等于禁用。

Persistent C++ SDK process; importing this module never connects hardware.
"""
import json
from collections import deque
import math
import os
from pathlib import Path
import queue
import subprocess
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
JOINT_LIMITS = {"THUMB_TMC_FE": 50, "THUMB_TMC_AA": 90,
                "FF_MCP": 100, "MF_MCP": 100, "RF_MCP": 100, "LF_MCP": 100}
FLEXORS = set(JOINT_LIMITS) - {"THUMB_TMC_AA"}
THUMB_TOLERANCE_DEG = 3.0


def grasp_settings(cfg):
    return {"stable_s": cfg.get("grasp_stable_s", 1.0),
            "angle_deg": cfg.get("grasp_stable_angle_deg", 1.0),
            "min_current": cfg.get("grasp_min_current_pct", 3)}


def thumb_error(joint, target):
    return (f"THUMB_TMC_AA 保持偏移：target={target:g}°, actual={joint['angle']:g}°, "
            f"current={joint['current']}%, mode={joint['mode']}, state={joint['state']}")


class GraspStability:
    """A settling heuristic, not proof of contact, object presence or grip force."""
    def __init__(self, cfg, opening=False):
        self.settings = grasp_settings(cfg)
        if opening:
            self.settings.update(stable_s=cfg.get("open_stable_s", .5),
                                 angle_deg=cfg.get("open_stable_angle_deg", 1.0))
        self.samples = deque()

    def update(self, now, joints, eligible):
        if not eligible:
            self.samples.clear()
            return False
        self.samples.append((now, {n: joints[n]["angle"] for n in JOINT_LIMITS}))
        cutoff = now - self.settings["stable_s"]
        # Retain one boundary sample so the window spans the full requested time.
        while len(self.samples) > 1 and self.samples[1][0] <= cutoff:
            self.samples.popleft()
        if len(self.samples) < 2 or now - self.samples[0][0] < self.settings["stable_s"]:
            return False
        return all(max(p[n] for _, p in self.samples) - min(p[n] for _, p in self.samples)
                   <= self.settings["angle_deg"] for n in JOINT_LIMITS)


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def validate_hand_config(cfg, grasp=False):
    angles = cfg["open_angles_deg"]
    if not isinstance(angles, dict) or set(angles) != set(JOINT_LIMITS):
        raise ValueError("open_angles_deg 必须包含 Lite1 六个主动关节")
    for name, angle in angles.items():
        if not finite(angle) or not 0 <= angle <= JOINT_LIMITS[name]:
            raise ValueError(f"{name} 角度超出 0–{JOINT_LIMITS[name]} 度")
    for key in ("hand_velocity", "hand_current"):
        if type(cfg[key]) is not int or not 1 <= cfg[key] <= 100:
            raise ValueError(f"{key} 必须是 1–100 的整数百分比")
    for key in ("hand_timeout_s", "grasp_wait_s"):
        if not finite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f"{key} 必须大于 0")
    if cfg["grasp_wait_s"] > cfg["hand_timeout_s"]:
        raise ValueError("grasp_wait_s 不能超过 hand_timeout_s")
    hold_current = cfg.get("thumb_hold_current_pct", cfg["hand_current"])
    if type(hold_current) is not int or not 1 <= hold_current <= 100:
        raise ValueError("thumb_hold_current_pct 必须是 1–100 的整数百分比")
    settings = grasp_settings(cfg)
    if not finite(settings["stable_s"]) or not 0 < settings["stable_s"] < cfg["hand_timeout_s"]:
        raise ValueError("grasp_stable_s 必须大于 0 且小于 hand_timeout_s")
    if not finite(settings["angle_deg"]) or not 0 < settings["angle_deg"] <= 3:
        raise ValueError("grasp_stable_angle_deg 必须在 (0, 3] 度范围内")
    if not finite(settings["min_current"]) or not 0 < settings["min_current"] <= 100:
        raise ValueError("grasp_min_current_pct 必须在 (0, 100] 范围内")
    open_s = cfg.get("open_stable_s", .5)
    open_angle = cfg.get("open_stable_angle_deg", 1.0)
    if not finite(open_s) or not 0 < open_s < cfg["hand_timeout_s"]:
        raise ValueError("open_stable_s 必须大于 0 且小于 hand_timeout_s")
    if not finite(open_angle) or not 0 < open_angle <= 3:
        raise ValueError("open_stable_angle_deg 必须在 (0, 3] 度范围内")
    if grasp:
        currents = cfg["grasp_currents_pct"]
        if not isinstance(currents, dict) or set(currents) != FLEXORS:
            raise ValueError("grasp_currents_pct 必须包含五个屈曲主动关节")
        for name, value in currents.items():
            if type(value) is not int or not -100 <= value <= 100 or value == 0:
                raise ValueError(f"{name} 闭合电流尚未配置：填写已验证方向的非零整数百分比（-100..100）")
            if abs(value) < settings["min_current"]:
                raise ValueError(f"{name} 目标电流小于 grasp_min_current_pct 判定阈值")


class CppHand:
    def __init__(self, cfg, telemetry=None):
        self.telemetry = telemetry
        self.cfg = cfg
        self.prepared_pose = None
        self.expected_modes = None
        self._lock = threading.RLock()
        self._messages = queue.Queue()
        self._broken = False
        binary = (ROOT / cfg["hand_bridge"]).resolve()
        sdk_root = (ROOT / cfg["cpp_sdk_dir"]).resolve()
        if not binary.is_file():
            raise RuntimeError(f"请先编译 C++ bridge：{binary}")
        if not (sdk_root / "config/ghandlite1.json").is_file():
            raise RuntimeError(f"找不到 C++ SDK Lite1 配置：{sdk_root}")
        env = dict(os.environ, GHAND_SDK_CONFIG=str(sdk_root / "config"))
        self.process = subprocess.Popen([str(binary), "--device", cfg["hand_interface"]],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1, env=env)
        self._reader = threading.Thread(target=self._read_output, daemon=True)
        self._reader.start()
        try:
            ready = self._receive(15)
            if ready.get("sdk_version") != "3.1.0" or ready.get("offline") is not False:
                raise RuntimeError(f"C++ bridge 版本或连接模式错误：{ready}")
            self.identity = ready
            if self.telemetry:
                self.telemetry.event("connected", device=ready)
            self.status()
        except BaseException as exc:
            if self.telemetry:
                self.telemetry.error("connect", exc)
            self.close()
            raise

    def _read_output(self):
        try:
            for line in self.process.stdout:
                self._messages.put(line)
        finally:
            self._messages.put(None)

    def _receive(self, timeout):
        try:
            line = self._messages.get(timeout=timeout)
        except queue.Empty as exc:
            self._broken = True
            raise TimeoutError("C++ hand bridge 响应超时") from exc
        if line is None:
            self._broken = True
            raise RuntimeError("C++ hand bridge 已退出，检查上方 SDK 错误输出")
        try:
            reply = json.loads(line)
            if not isinstance(reply, dict) or not isinstance(reply.get("ok"), bool):
                raise ValueError("missing boolean ok")
        except (ValueError, TypeError) as exc:
            self._broken = True
            raise RuntimeError(f"C++ bridge 响应格式错误：{line[:200]}") from exc
        if not reply["ok"]:
            raise RuntimeError(reply.get("error", "C++ SDK 请求失败"))
        return reply

    def request(self, action, **fields):
        with self._lock:
            telemetry = getattr(self, "telemetry", None)
            if telemetry and action != "status":
                telemetry.event("request", action=action, fields=fields)
            try:
                reply = self._request(action, **fields)
            except Exception as exc:
                if telemetry:
                    telemetry.error(action, exc)
                raise
            if telemetry:
                if action == "status":
                    telemetry.status(reply)  # Capture faults before status() raises.
                else:
                    telemetry.event("reply", action=action, reply=reply)
            return reply

    def _request(self, action, **fields):
        with self._lock:
            if self._broken:
                raise RuntimeError("C++ bridge 已失去通信")
            try:
                self.process.stdin.write(json.dumps({"action": action, **fields}, allow_nan=False) + "\n")
                self.process.stdin.flush()
            except (BrokenPipeError, OSError) as exc:
                self._broken = True
                raise RuntimeError("C++ bridge 管道已断开") from exc
            return self._receive(3)

    def status(self, check_modes=True):
        data = self.request("status")
        if data["fault"]:
            raise RuntimeError("Lite1 报告故障")
        joints = data["joints"]
        if set(joints) != set(JOINT_LIMITS):
            raise RuntimeError("Lite1 主动关节反馈不完整")
        for name, joint in joints.items():
            if joint["error"] or joint["state"] not in (0, 1, 2) or not finite(joint["angle"]) or not finite(joint["current"]):
                raise RuntimeError(f"Lite1 {name} 反馈异常：{joint}")
            if check_modes and self.expected_modes is not None:
                if not data["enabled"] or joint["state"] not in (1, 2) or joint["mode"] != self.expected_modes[name]:
                    raise RuntimeError(f"Lite1 {name} 未保持预期的控制模式/使能状态")
        if check_modes and self.expected_modes is not None and self.prepared_pose is not None:
            target = self.prepared_pose["THUMB_TMC_AA"]
            if abs(joints["THUMB_TMC_AA"]["angle"] - target) > THUMB_TOLERANCE_DEG:
                raise RuntimeError(thumb_error(joints["THUMB_TMC_AA"], target))
        return data

    def move(self, action):
        grasp = action == "grasp"
        if action not in ("open", "grasp"):
            raise ValueError(action)
        validate_hand_config(self.cfg, grasp=grasp)
        angles = self.cfg["open_angles_deg"]
        if grasp and self.prepared_pose != angles:
            raise RuntimeError("先执行预抓张手，再进行电流抓取")
        # Explicit release may recover from drift; still reject faults/bad feedback.
        self.status(check_modes=grasp)
        self.request(action, open_angles_deg=angles,
                     grasp_currents_pct=self.cfg["grasp_currents_pct"],
                     hand_velocity=self.cfg["hand_velocity"],
                     # In CUSTOM grasp only AA uses this POSITION current limit;
                     # flexor CURRENT targets are set independently by the bridge.
                     hand_current=(self.cfg.get("thumb_hold_current_pct", self.cfg["hand_current"])
                                   if grasp else self.cfg["hand_current"]))
        expected = {name: 2 if grasp and name in FLEXORS else 0 for name in JOINT_LIMITS}
        self.expected_modes = None
        started = time.monotonic()
        stability = GraspStability(self.cfg, opening=not grasp)
        last = None
        issues = ["尚无反馈"]
        while time.monotonic() - started < self.cfg["hand_timeout_s"]:
            time.sleep(0.05)
            data = self.status(check_modes=False)
            last = data
            joints = data["joints"]
            issues = [] if data["enabled"] else ["手未使能"]
            for name in expected:
                j = joints[name]
                if j["state"] not in (1, 2) or j["mode"] != expected[name]:
                    issues.append(f"{name}: mode={j['mode']} (需要 {expected[name]}), state={j['state']}")
            for name in (("THUMB_TMC_AA",) if grasp else JOINT_LIMITS):
                if abs(joints[name]["angle"] - angles[name]) > THUMB_TOLERANCE_DEG:
                    issues.append(thumb_error(joints[name], angles[name]) if name == "THUMB_TMC_AA"
                                  else f"{name}: target={angles[name]}°, actual={joints[name]['angle']}°")
            now = time.monotonic()
            if grasp:
                for name in sorted(FLEXORS):
                    actual = joints[name]["current"]
                    target = self.cfg["grasp_currents_pct"][name]
                    if actual * target <= 0 or abs(actual) < stability.settings["min_current"]:
                        issues.append(f"{name}: current={actual}% 与目标方向不符或低于阈值 "
                                      f"{stability.settings['min_current']}% (目标 {target}%)")
                settled = stability.update(now, joints, eligible=not issues)
                if not settled:
                    issues.append(f"关节角度尚未连续 {stability.settings['stable_s']:g}s "
                                  f"稳定在 {stability.settings['angle_deg']:g}° 波动范围内")
                if now - started < self.cfg["grasp_wait_s"]:
                    issues.append("尚未达到最短抓取等待时间")
            else:
                if not stability.update(now, joints, eligible=not issues):
                    issues.append(f"张手角度尚未连续 {stability.settings['stable_s']:g}s "
                                  f"稳定在 {stability.settings['angle_deg']:g}° 波动范围内")
            if not issues:
                self.expected_modes = expected
                self.prepared_pose = dict(angles)
                if grasp:
                    print("夹持反馈已稳定，继续保持电流（未检测物体存在或滑移）。", flush=True)
                else:
                    target = angles["THUMB_TMC_AA"]
                    actual = joints["THUMB_TMC_AA"]["angle"]
                    print(f"张手已稳定：侧摆目标={target:g}°，实测={actual:g}°，"
                          f"偏差={actual-target:+.2f}°。", flush=True)
                return
        feedback = json.dumps(last, ensure_ascii=False)
        raise TimeoutError(f"Lite1 {action} 未确认：" + "；".join(issues)
                           + f"\n最后反馈（停止前）：{feedback}")

    def stop(self):
        self.expected_modes = None
        self.prepared_pose = None
        return self.request("stop")

    def close(self):
        with self._lock:
            if self.process.poll() is None:
                try:
                    if not self._broken:
                        self.request("quit")
                except Exception:
                    pass
                try:
                    self.process.stdin.close()  # EOF also makes bridge stop before disconnect.
                except OSError:
                    pass
                try:
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.process.terminate()
                    try:
                        self.process.wait(timeout=1)
                    except subprocess.TimeoutExpired:
                        self.process.kill()
                        self.process.wait(timeout=1)
            self._reader.join(timeout=1)
            self.process.stdout.close()
            if not self.process.stdin.closed:
                self.process.stdin.close()
