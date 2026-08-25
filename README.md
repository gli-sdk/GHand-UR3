# ur3_ghand

UR3 机械臂 + G5 灵巧手控制包。从 `robot_vision_grasp/adaptive-grasp` 解耦出来的独立仓库，只改写 import 命名空间、不改逻辑；原仓库只读未动。

## 模块划分

三层单向依赖：`arm → adaptive_grasp → hand`

| 子包 | 作用 | 顶层导出 |
|---|---|---|
| `ur3_ghand.hand` | 手·基础控制（G5 SDK，EtherCAT / CAN-FD / RS-485） | `GHand`, `CommType`, `CtrlMode`, `JointCommand`, `JointId`, `ProductType`, `TactileSensorId`, `CommunicationError`, `HandStateError`, `configure_logging` |
| `ur3_ghand.adaptive_grasp` | 手·自适应抓取扩展 | `AdaptiveGrasper` |
| `ur3_ghand.arm` | 臂·基础控制 + 协调器 | `HandWithArmSystem`, `SystemConfig` + 6 个 IK/FK 函数 |

顶层 `import ur3_ghand` 共导出 **13 个名字**，import 顺序 hand → adaptive_grasp → arm。

## 环境与安装

- Python ≥ 3.10
- 依赖：numpy / pybullet / matplotlib / urx / pysoem / netifaces / collision_sdk（**不在 PyPI**，需随包 wheel）

```bash
# 1. 先装 collision_sdk（不在 PyPI，用 wheels/ 下的 wheel）
#    ⚠ wheels/ 现有：cp312-Linux、cp313-Windows。
#      当前开发机是 Python 3.13 Linux，两个 wheel 均不匹配，已手动装好；
#      换新机器 3.13 Linux 时需自行重打成 py3-none-any（纯 Python 包），或用 3.12 环境。
pip install wheels/collision_sdk-*.whl

# 2. 安装本包（editable；URDF / config 资源定位依赖从仓库根运行）
pip install -e .
```

> 注：`setup.cfg` 的 `install_requires` 未包含 pybullet / urx。要一次装齐依赖，用 `pip install -r requirements.txt`。

## 快速开始

```bash
# 冒烟导入
python -c "import ur3_ghand; print(len(ur3_ghand.__all__))"    # 期望 13
python -c "from ur3_ghand.hand import GHand; from ur3_ghand.adaptive_grasp import AdaptiveGrasper; from ur3_ghand.arm import HandWithArmSystem, SystemConfig; print('ok')"

# 基础示例（前 2 个离线，后 2 个需硬件）
python examples/basic/ur3_g5_fk.py              # 离线正运动学，输出 G5 掌心 4x4 位姿
python examples/basic/scan_workspace.py --step 0.05   # 可达性扫描（全量约 18 分钟，快版约几分钟）
python examples/basic/arm_move.py               # 臂：IK + urx movej（需硬件）
python examples/basic/teach_pose.py             # 臂：示教定位（需硬件）

# 扩展示例（需 UR3 / G5 在线）
python examples/extended/fixed_target_grasp.py  # 臂+手协调：固定目标抓取（无视觉）
python examples/extended/adaptive_grasp_demo.py # 手：自适应抓取全流程
```

## 示例速查（9 个）

### 基础（`examples/basic/`，hand / arm 独立基础控制）

| 子模块 | 示例 | 说明 | 需要硬件 |
|---|---|---|---|
| arm | `ur3_g5_fk.py` | 离线正运动学 | 否 |
| arm | `scan_workspace.py` | 可达性扫描 → `outputs/` | 否 |
| arm | `arm_move.py` | IK + urx movej 运动 | 是 |
| arm | `teach_pose.py` | 示教定位 | 是 |
| hand | `hk_test_hand_release.py` | 释放冒烟 | 是 |
| hand | `preset_gesture_turning.py` | 预设手势 | 是 |
| hand | `diagnose_ethercat_hand.py` | EtherCAT 诊断 | 是 |

### 扩展（`examples/extended/`，自适应抓取 / 协调）

| 子模块 | 示例 | 说明 | 需要硬件 |
|---|---|---|---|
| adaptive_grasp | `adaptive_grasp_demo.py` | 自适应抓取全流程 | 是 |
| 协调 | `fixed_target_grasp.py` | HandWithArmSystem 固定目标抓取 | 是 |

## 目录结构

```
ur3_ghand/
├── src/ur3_ghand/
│   ├── __init__.py          # 13 个导出
│   ├── hand/                # G5 手 SDK（含 comm/ 多总线）
│   ├── adaptive_grasp/      # 自适应抓取
│   └── arm/                 # 协调器 + urdf_kinematics/
├── examples/
│   ├── basic/               # 基础示例（hand / arm 独立控制，7 个）
│   └── extended/            # 扩展示例（自适应抓取 / 协调，2 个）
├── URDF/                    # ur3 / ur3_g5 / G5-URDF-right-hand
├── config/xiaoyao_hand.json
├── wheels/collision_sdk-*.whl
├── requirements.txt / setup.py / setup.cfg
```

## 与原仓库的差异（代码层面的全部改动点）

- `arm/urdf_kinematics/ur3_g5_kinematics.py:16`：URDF 定位 `parents[2]` → `parents[4]`（新布局嵌套深 2 层）
- 全包 import 改写为 `ur3_ghand.*` 命名空间（`ghand` → `ur3_ghand.hand`，`adaptive_grasp` → `ur3_ghand.adaptive_grasp`，`hand_with_arm` → `ur3_ghand.arm`，`hand_with_arm_urdf_kinematics` → `ur3_ghand.arm.urdf_kinematics`）
- 日志命名空间 `ghand` / `hand_with_arm.system` 保留（纯标签，不影响功能）

## 已知限制

- `collision_sdk` 不在 PyPI，依赖随包 wheel；wheel 目前仅 cp312-Linux、cp313-Windows
- URDF 与 `config/` 资源未打进 wheel，定位依赖从仓库根运行（editable install 或 clone 后原位跑）
- `scan_workspace.py` 全量扫描约 18 分钟（`--step 0.05` 可加快）
- 硬件示例需要 UR3 / G5 在线
