# GHand-UR3

[English](README.md) | **简体中文**

GHand-UR3 提供 UR3 机械臂与 GHand 灵巧手的协同控制示例。你可以用 GHand 5 模型计算掌心位姿、分析可达空间，也可以在实机上用 GHand 5 抓取目标，或用 GHand Lite1 反复提起物体并放回原位。

[Lite1 操作指南](#lite1) · [GHand 5 安装与示例](#ghand-5) · [机器人模型](URDF/) · [故障排查](#故障排查)

## 实机演示

| 汽车电器零部件转运 |
| :---: |
| [![UR3 与 GHand 转运汽车零部件](docs/transfer-preview-en.gif)](docs/transfer-en.mp4) |
| [▶ 观看完整视频（MP4）](docs/transfer-en.mp4) |

## 选择使用方式

所有示例均需 Python 3.10 或更高版本。

| 使用场景 | 所需环境和设备 | 入口 |
|---|---|---|
| 离线预览 Lite1 抓放路径 | 仅需 Python | [抓放脚本](examples/basic/lite1_pick_place.py) |
| 离线分析 GHand 5 工作空间 | [本仓库的 Python 包及依赖](#ghand-5) | [掌心位姿](examples/basic/ur3_g5_fk.py) · [工作空间扫描](examples/basic/scan_workspace.py) |
| GHand 5 实机抓取 | 上述 Python 环境、UR3、GHand 5（EtherCAT、CAN-FD 或 RS-485） | [固定目标抓取](examples/extended/fixed_target_grasp.py) · [自适应抓取](examples/extended/adaptive_grasp_demo.py) |
| Lite1 实机循环抓放 | UR3、GHand Lite1（EtherCAT）、Linux、urx、CMake ≥ 3.16、C++11 编译器、GHand C++ SDK 3.1.0 | [编译桥接程序与示教](#lite1) |

## 相关仓库

| 项目 | 用途 | 仓库 |
|---|---|---|
| GHand C++ SDK | Lite1 桥接程序使用的手部控制接口 | [GitHub · V3.1.0](https://github.com/gli-sdk/GHand-Cpp-SDK/tree/V3.1.0) |
| GHand Python SDK | 独立的灵巧手控制与状态读取示例 | [GitHub](https://github.com/gli-sdk/GHand-Python-SDK) |

## 快速开始

```bash
git clone https://github.com/gli-sdk/ghand_ur3.git
cd ghand_ur3
```

### 离线预览抓放路径

在仓库根目录运行以下命令，无需连接设备或安装 SDK。

```bash
python examples/basic/lite1_pick_place.py
```

终端会显示抓取点 A、A 正上方的路径点和动作顺序。每次循环都在 A 点抓取，沿竖直方向抬升，再回到 A 点释放。

### Lite1

先在 Linux 上编译 GHand C++ SDK 3.1.0，确认 SDK 目录下有 `build/libghand.so.3.1.0` 和 `config/ghandlite1.json`。替换下面的示例路径，在仓库根目录执行。

```bash
SDK=/path/to/GHand-Cpp-SDK
python -m pip install urx
cmake -S native/lite1_bridge -B build -DGHAND_SDK_ROOT="$SDK"
cmake --build build -j2
```

#### 配置

按现场设备修改 [Lite1 配置](config/lite1_pick_place.json)。仓库中的值来自测试现场。

- 将 `cpp_sdk_dir` 设为上面编译时使用的 SDK 目录，`robot_ip` 设为 UR3 地址，`hand_interface` 设为 EtherCAT 网卡名。
- 示教保存的 `a_pose` 包含 XYZ 坐标（米）和旋转向量（弧度）。`clearance_m` 指定沿基座 Z 轴抬升的距离（米）。运动前核对 `arm_velocity`（m/s）和 `arm_acceleration`（m/s²）。
- `open_angles_deg` 指定预抓和释放角度（度）。先确认五个屈曲关节的闭合方向，再将 `grasp_currents_pct` 设为带符号的非零整数电流百分比。拇指侧摆关节保持位置。

#### 只读检查

```bash
python examples/basic/lite1_pick_place.py --status
python examples/basic/lite1_pick_place.py --arm-status
```

#### 示教与执行

> **安全提示**　Lite1 启动自动回位时会调整机械臂的位置和姿态。请清空回位和升降路径。脚本无法检测障碍物或判断物体是否抓牢。长时间测试中出现过掉链、拇指堵转和关节过温。

每次运行 `python examples/basic/lite1_pick_place.py` 时，按以下顺序选择参数。

1. `--hand-test` 只控制手。按 `p` 预抓、`g` 抓取、`o` 释放、`q` 停止并退出。
2. `--teach` 会驱动手到预抓手型并保持。用示教器将机械臂调整至 A 点，退出自由驱动，停止示教器程序，按回车保存。更改预抓手型后需重新示教。
3. 不带参数运行，预览新路径。确认路径畅通后，用 `--execute --cycles 1` 试运行一轮。启动时机械臂可能先抬升，再调整 XY 和姿态，随后下降到 A 点。

按 Ctrl+C 会尝试停止机械臂和手，不会自动释放物体或回到 A 点。通信中断时，停止指令可能无法送达。

#### 故障排查

- EtherCAT 初始化失败时，检查网卡名、链路和 `build/lite1_hand_bridge` 的原始套接字权限。
- 若 `--status` 在显示关节详情前退出，先关闭其他 SDK 连接，再直接读取桥接程序的反馈。将 `eth0` 换成现场网卡名，沿用上面的 `SDK` 路径。

```bash
GHAND_SDK_CONFIG="$SDK/config" ./build/lite1_hand_bridge --device eth0 <<'EOF'
{"action":"status"}
{"action":"quit"}
EOF
```

关节错误码 12 表示电机过温。请保存反馈并排查故障后再运行。脚本不会自动清错。

### GHand 5

在仓库根目录安装匹配的 [collision_sdk 安装包](wheels/)。以下以 Linux x86_64 和 CPython 3.12 为例。Windows x64 和 CPython 3.13 请改用 `cp313` 安装包。连接硬件前先离线验证掌心位姿。

```bash
python -m pip install wheels/collision_sdk-0.1.0-cp312-cp312-linux_x86_64.whl
python -m pip install -r requirements.txt
python -m pip install -e .
python examples/basic/ur3_g5_fk.py
```

## 目录与文档

- [examples/](examples/) 提供[基础控制](examples/basic/)和[扩展抓取](examples/extended/)示例。
- [config/](config/) 保存 Lite1 抓放参数，字段和单位见[配置参考](#配置)。
- [native/lite1_bridge/](native/lite1_bridge/) 包含 Lite1 的 C++ 桥接程序。
- [src/ur3_ghand/](src/ur3_ghand/) 包含 UR3 与 GHand 5 的 Python 控制模块。
- [docs/](docs/) 存放演示动图和视频。

## 参与贡献

欢迎通过 [GitHub Issues](https://github.com/gli-sdk/ghand_ur3/issues) 提交问题和功能建议，也欢迎通过 Pull Request 贡献代码。报告问题时，请附上手型、操作系统、SDK 版本、复现命令和错误日志。

## 联系我们

产品咨询与商务合作，请发送邮件至 [info@glitech.com](mailto:info@glitech.com)。

## 致谢与许可证

Lite1 示例使用 `urx` 控制 UR3，通过 GHand C++ SDK 控制灵巧手。

本仓库中的 Python 包采用 [MIT 许可证](https://opensource.org/license/mit)。第三方 SDK 和依赖库遵循各自的许可证。
