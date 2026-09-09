# PICO 遥操驱动 UR3（仿真先行）——设计

日期：2026-09-09
状态：已评审草案（待用户确认）
目标仓库：`/home/jdzhang/workspace/ur3_ghand`
参考实现：`/home/jdzhang/new_workspace/ghand_r1`（R1 人类体的 PICO 遥操，只读参考，不 import）

---

## 1. 目标

把 ghand_r1 里“PICO 手柄遥操”的**方式**复用到 Universal Robots UR3 上：操作者握 PICO 手柄，**捏 grip 激活后，UR3 末端（法兰/ee_link）以锚点相对增量的方式连续跟随手柄运动**；松手/丢跟踪即保持。

按“**分层验证、先仿真后真机**”落地：本次交付到 **pybullet 仿真伺服闭环（M1–M3）**；真机实时伺服（M4）只定义好后端接缝，留待下一阶段。

**刻意不做（本次非目标）**
- 不在真机 UR3 上跑（M4）。
- 不实现 G5 手的真实控制——仅预留 `HandDriver` 接缝与“手命令”数据通道，本阶段用空实现。
- 不做视觉/抓取规划，不做 R1 腰转/双肩对称控制。

---

## 2. 复用的“方式”是什么（来自 ghand_r1 的通用逻辑）

R1 的实现里可移植的核心不是 PICO SDK，而是锚点相对增量映射，见
`ghand_r1/src/retargeting/pico_mapping.py` 的 `PicoR1DualArmIK` 与
`ghand_r1/src/retargeting/arm_ik.py`：

1. 手柄 `tracking_valid` 且 `active`（捏 grip 激活）才参与控制。
2. 激活瞬间记锚点：手柄位姿 `(p_anchor, q_anchor)` + 机械臂当前末端位姿 `T_anchor_ee`。
3. 每帧：`dp_pico = p - p_anchor`，`dq = q * q_anchor^-1` → 转旋转向量 `dr_pico`。
4. 坐标系变换：`dp_robot = R @ dp_pico`、`dr_robot = R @ dr_pico`（固定旋转阵）。
5. 死区 + 缩放 + 增益：`dp_robot *= deadzone → scale*pos_gain`，`dr_robot *= deadzone → rot_gain`。
6. 目标位姿：位置 `anchor + dp_robot`；姿态 `dR(dr_robot) @ R_anchor`（dR 为世界系/机器人基座系旋转）。
7. IK 由当前关节热启动求 10 关节（R1 双臂）；UR3 为单臂 6 关节，语义完全一致、更简单。

UR3 侧可复用的现成件（位于本仓库）：
- 运动学：`src/ur3_ghand/arm/urdf_kinematics/ur3_g5_kinematics.py`
  - `link_forward_kinematics("ee_link", q)` → 4×4
  - `link_inverse_kinematics("ee_link", target, rest_poses=...)` → 多解
  - URDF 根为 `physical_base_link`（=UR 控制器基座系），`ee_link` 即法兰。
- 仿真/驱动依赖：pybullet、urx（已装）。
- 本机无 PICO 服务（`/opt/apps/roboticsservice` 缺失），故输入源做成可插拔。

---

## 3. 架构与文件布局

单向分层，各层只经接口交互：

```
输入源(InputSource)  →  映射(Mapper)  →  IK  →  输出后端(ArmDriver [+未来 HandDriver])
        ↑                                                       ↑
   可选: 合成/真PICO                                       仿真 / 真机(以后)
```

落在 ur3_ghand 仓库：

| 路径 | 作用 |
|---|---|
| `src/ur3_ghand/teleop/__init__.py` | 包导出 |
| `src/ur3_ghand/teleop/types.py` | 数据类：`ControllerSample`（左右手 pose/quat/grip/active/按钮 + head 姿态）、`Targets`（臂关节角 + 可选手命令） |
| `src/ur3_ghand/teleop/sources.py` | 输入源接口 + `PicoJsonSource`（轮询 PICO state JSON）+ `SyntheticSource`（键盘 6D jog） |
| `src/ur3_ghand/teleop/mapper.py` | 单臂锚点增量映射（结构对应 pico_mapping.py 单臂化），纯函数 + 状态 |
| `src/ur3_ghand/teleop/arm_ik.py` | FK/IK 工具：`fk(q)→4×4`、`solve_ik(pose_4x4)→q6\|None`；以 `physicsClientId/robotId` 为参数（只在“前 6 个 revolute=UR3”上算、带 URDF 限位）。SimArmDriver 用仿真 client、M4 真机用独立 DIRECT client，**同一份逻辑** |
| `src/ur3_ghand/teleop/drivers.py` | `ArmDriver` 接口（`get_joints/fk/solve_ik/servo_to`）；`SimArmDriver`（pybullet GUI/DIRECT，经 arm_ik 在自身 client 上做 FK/IK）；`NullHandDriver` 预留 |
| `src/ur3_ghand/teleop/loop.py` | 主循环：读源→激活判定→锚点→映射→IK→下发；安全/超时/夹取逻辑 |
| `config/pico_teleop.yaml` | 全部可调参数（见 §6） |
| `examples/teleop/pico_ur3_teleop.py` | 入口：`--source synthetic|pico --backend sim [--gui|--headless] [--dry-run] [--selftest]` |
| `docs/superpowers/plans/…` | （下一步）实现计划 |

**跨仓库解耦**：ur3_ghand 不 import ghand_r1。真 PICO 时由 ghand_r1 的
`src/pico/reader.py` + `scripts/run_pico_dual_bridge.sh` 照旧产出
`/tmp/r1_pico_state.json`，本包只读该文件（路径在 YAML 配）。

---

## 4. 接口契约

### 4.1 输入源
```python
class InputSource:
    def read(self) -> ControllerSample: ...   # 每次调用取最新一帧
```
`ControllerSample`：
```python
@dataclass
class ControllerSample:
    timestamp: float
    head_orientation: tuple[float,...]|None        # x,y,z,w
    left:  ControllerState   # pose(xyz), quat(xyzw), grip, active,
    right: ControllerState   #        tracking_valid, trigger, a/b, thumbstick...
```
字段名与 ghand_r1 `reader.py` 写出的 JSON 结构对齐，便于将来直接喂罐头文件。
`PicoJsonSource`：轮询 state 文件，`time.time()-timestamp > tracking_timeout` 视为丢跟踪。
`SyntheticSource`：键盘 6D jog。为了“同一代码路径”，合成源的虚拟控制器坐标 **取机器人基座系**（映射 R 用单位阵），这样 R1 的锚点增量代码被真实跑一遍。

### 4.2 输出后端
```python
class ArmDriver:
    def get_joints(self) -> list[float]: ...              # 当前 6 关节角(rad)
    def fk(self, q: Sequence[float]) -> np.ndarray: ...   # 4x4，ee_link 在 robot base
    def solve_ik(self, target: np.ndarray) -> list[float] | None: ...  # 单次，最近解
    def servo_to(self, q: Sequence[float], dt: float) -> None: ...      # 平滑逼近
```
把 FK/IK 放进后端接口，是为了**单一代码路径**：循环层不关心 IK 在哪算。锚点激活时用 `fk(get_joints())` 记锚点；每帧 `solve_ik(目标位姿)` 得 q；`servo_to(q)` 下发。

`SimArmDriver`：**自己**持有一个 pybullet client（GUI 或 DIRECT）并加载 **`URDF/ur3_g5/ur3_g5.urdf`**
（基座 `physical_base_link` = 真机 UR 基座系，与现有 IK 模块/真机示例同一约定；G5 各关节复位到 0 并冻结，
仅当负载渲染）。FK/IK 由 `arm_ik.py` 工具在该 client 上执行（IK 以当前关节为 restPose → `calculateInverseKinematics`
天然给出最近解）。`servo_to` 走速度受限插值器，在子步里平滑逼近目标，模拟 UR 控制器对 `servoj` 的连续执行（见 §5）。
同时绘制“目标手柄”标记（期望 ee_link 位姿的小坐标系）与真实 arm。
- 真机 M4 接缝：同一接口的 `UrxServoDriver`（`get_joints` 读 UR 实际角度；FK/IK 在自己进程的 DIRECT client 上算，帧约定一致；`servo_to` 走 urx realtime `servoj` 或 ur_rtde `servoJ`）。**不在本次范围**。
- ⚠ 不采用 `URDF/ur3/ur3.urdf`：其 mesh 相对路径破损、缺少 `physical_base_link`，易与真机 IK 帧不一致。

### 4.3 手(G5)控制接缝（只留缝，不实现）
```python
class HandDriver:                       # 预留，本阶段 NullHandDriver
    def command(self, cmd: HandCommand) -> None: ...
```
`Targets` 里带可选的 `hand_command`。M2 阶段 `NullHandDriver` 直接丢弃。
将来把“第二只手柄/同手柄按键”经 mapper 输出 `HandCommand`（开/合/预设手势）时，
**核心层(mapper/loop)无需改动**。mapper 侧预留 `hand_mapping: off` 配置位。

---

## 5. 仿真伺服闭环（本次“做出来”的主体）

- 物理：pybullet，`--gui` 用 GUI（本机 `DISPLAY=:1`），`--headless` 用 DIRECT。
  统一载入 `URDF/ur3_g5/ur3_g5.urdf`（基座/ee_link 与真机 IK 约定一致），G5 关节复位 0 并冻结（仅渲染）。
- 视觉：画 ee_link 处一个小坐标系；画“目标手柄”标记显示期望位姿，用于对“跟没跟上”做目测。
- 伺服语义：主循环按控制周期（默认 60 Hz）产出一组目标关节角；交给速度受限插值器，
  以远高于控制周期的子步把仿真关节平滑推向目标（等效 UR 控制器内部对连续 `servoj` 的响应），
  从而验证“连续跟随手柄”在手感层的可行性，而不是一步一蹦。
- FK/IK：与仿真显示在**同一个 pybullet client** 上（见 §4.2），避免多客户端/多 URDF 帧偏差。
  每帧以 `driver.get_joints()`（上一拍插值结果）为种子求最近 IK 解。
- `--dry-run`：只跑 映射+IK，打印/不驱动仿真关节；用于无 GUI/CI 数值校验。
- 帧率与延迟可配（`control_hz`、`servo_substeps`），用来感觉得到“跟得紧不紧”。

---

## 6. 映射参数（config/pico_teleop.yaml）

从 ghand_r1 `config/ik.yaml`、`config/teleop.yaml` 摘取并单臂化：

```yaml
input:
  state_file: /tmp/r1_pico_state.json
  tracking_timeout_s: 0.75
mapping:
  control_frame: ee_link            # 或 tcp(g5_palm_sphere) 留作可选项
  R_pico_to_ur3: [[1,0,0],[0,1,0],[0,0,1]]   # 3x3 固定旋转；合成源走机器人系→单位阵；真机前按站位做一次对齐校准
  delta_scale: 0.5                  # 人手位移 → UR3 末端位移 缩放（UR3 工作空间小）
  pos_gain: 1.0
  rot_gain: 1.0
  deadzone_pos_m: 0.005
  deadzone_rot_rad: 0.05
  hand_mapping: off                 # 预留：off | grip_grasp | ...
activation:
  mode: grip                        # 按住激活，松手保持（工业臂更安全）；toggle 可配
  grip_press_threshold: 0.55
  grip_release_threshold: 0.35
  side: right                       # UR3 单臂默认右手柄
arm:
  robot_ip: 192.168.1.101           # 仅 M4 用
  acc: 0.8                          # 仅 M4 movej 回参考
  vel: 0.8
sim:
  urdf: URDF/ur3_g5/ur3_g5.urdf     # 与真机 IK 帧一致（physical_base_link→ee_link）
  control_hz: 60
  servo_substeps: 20
  max_step_m: 0.005                 # 单拍平移夹取上限（防抖）
  max_step_rad: 0.05                # 单拍旋转夹取上限
  max_vel_deg_s: 45                 # 插值器速度上限（手感）
```

---

## 7. 安全与错误处理（仿真期已内建，真机复用的语义）

- 未激活 / 丢跟踪 / 超时 → 保持当前关节，不回弹。
- IK 无解或越界 → 保持最近有效关节角；关节角夹到 URDF 限位。
- 单拍增量夹取（`max_step_*`）避免手抖造成急动。
- 异常/KeyboardInterrupt → 平滑停住并清理 pybullet。
- `active` 状态机与 R1 一致（`GripToggle`/hold 语义），便于将来复用到真机。

---

## 8. 分层验证与成功标准

**M1 映射+IK 数值自检（无仿真、可 CI）**
`--selftest`：
- 脚本化输入：激活锚点后给 +X/+Y/+Z 各一个单位步进，给一个 yaw 增量。
- 断言 ee_link FK 位移方向与映射约定一致、幅度 ≈ `delta_scale*pos_gain*步长`（容差内）；
- 连续两拍 IK 关节差 < 阈值（不跳腕）；越界输入不 NaN、保持最近解。

**M2 仿真伺服闭环（pybullet GUI，真验收点）**
- 启动 `pico_ur3_teleop.py --source synthetic --backend sim --gui`。
- 键盘 6D jog 时：激活 → 目标标记平滑移动 → UR3 连续跟随、无跳变；松手 → 保持。
- 推到工作空间边缘：不 NaN、不穿限位、保持最近解。

**M3 PICO 输入源（罐头文件单测）**
- 写假 `/tmp/…state.json`（含 left/right/head/active）逐帧步进：断言 PicoJsonSource 解析、
  超时判定、mapping 输出正确；不依赖真手柄、可无头跑。
- （若用户把 PICO 服务装到本机）接真手柄做主观手感验证。

**M4（下一阶段，不在本次交付）真机后端**
- 同一 `ArmDriver` 接口换 `UrxServoDriver`；先在 URSim/回参考位姿下小范围试跑，
  逐步加大；保留急停与远程模式确认。

---

## 9. 假设 / 待确认

- 控制帧默认 `ee_link`（法兰），G5 只当负载。若想掌心 TCP 跟随，切 `control_frame: tcp` 即可
  （G5 掌心相对 ee_link 的 offset 已存在 `tcp_pose_in_ee_link`）。
- 仿真期本机没有 PICO 服务，默认用合成源；M3 的 JSON 源以罐头文件验证。
- pybullet 仿真只验证“运动生成 + 伺服手感”，不做碰撞/动力学保真。
- 旋转映射按机器人基座世界系（去掉 R1 的 pitch/yaw 衰减）。
- 单臂默认用**右手柄**，`side` 可配成 left。
- 仿真统一用 `ur3_g5.urdf`、单一 pybullet client（GUI/DIRECT 二选一）；FK/IK 与显示同 client，
  只在“前 6 个 revolute”上算并把 G5 关节冻结，避免与真机 IK 帧不一致和多客户端串台。

## 10. 范围外（明确不做）
- 真机连接、碰撞检测避障、视觉、抓取序列、双手协调、G5 手指真实驱动。
