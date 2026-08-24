# ur3_ghand

UR3 机械臂 + G5 灵巧手控制包（独立于 robot_vision_grasp 项目的解耦仓库）。

## 安装

```bash
pip install -e .
```

若环境中未安装 `collision_sdk`，请先安装随包复制的 wheel：

```bash
pip install wheels/collision_sdk-*.whl
```

## 子包职责

- `ur3_ghand.hand` — 手·基础控制（G5 灵巧手 SDK，EtherCAT/CAN-FD/RS-485）
- `ur3_ghand.adaptive_grasp` — 手·自适应抓取扩展
- `ur3_ghand.arm` — 臂控制 + 协调器（含 `ur3_ghand.arm.urdf_kinematics` 运动学）

依赖方向：`arm → adaptive_grasp → hand`。

## 示例

离线示例（不接硬件）：
- `python examples/ur3_g5_fk.py` — UR3+G5 正运动学
- `python examples/scan_workspace.py` — 可达性扫描（结果写入 `outputs/`）

完整抓取示例：`python examples/adaptive_grasp_demo.py`
