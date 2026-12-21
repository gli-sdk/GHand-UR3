# GHand-UR3

[English](README.md) | **简体中文**

GHand-UR3 提供 UR3 机械臂与 GHand 灵巧手的协同控制示例。你可以用 GHand 5 模型计算掌心位姿、分析可达空间，也可以在实机上用 GHand 5 抓取目标，或用 GHand Lite1 反复提起物体并放回原位。

[Lite1 操作指南](docs/lite1-usage.md) · [GHand 5 安装与示例](docs/legacy-g5.md) · [机器人模型](URDF/) · [故障排查](docs/lite1-troubleshooting.md)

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
| 离线分析 GHand 5 工作空间 | [本仓库的 Python 包及依赖](docs/legacy-g5.md) | [掌心位姿](examples/basic/ur3_g5_fk.py) · [工作空间扫描](examples/basic/scan_workspace.py) |
| GHand 5 实机抓取 | 上述 Python 环境、UR3、GHand 5（EtherCAT、CAN-FD 或 RS-485） | [固定目标抓取](examples/extended/fixed_target_grasp.py) · [自适应抓取](examples/extended/adaptive_grasp_demo.py) |
| Lite1 实机循环抓放 | UR3、GHand Lite1（EtherCAT）、Linux、urx、CMake ≥ 3.16、C++11 编译器、GHand C++ SDK 3.1.0 | [编译桥接程序与示教](docs/lite1-usage.md) |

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

### 运行实机

**GHand Lite1**　按[操作指南](docs/lite1-usage.md)编译桥接程序，核对[抓放配置](config/lite1_pick_place.json)。先用 `--status` 和 `--arm-status` 分别读取手和机械臂的状态，再测试手型、重新示教 A 点并预览路径。

> **安全提示**　Lite1 启动自动回位时会调整机械臂的位置和姿态。请清空回位和升降路径。脚本无法检测障碍物或判断物体是否抓牢。长时间测试中出现过掉链、拇指堵转和关节过温，详见[测试记录](docs/lite1-project-status.md)。

**GHand 5**　按[安装指南](docs/legacy-g5.md)配置本仓库的 Python 包，先运行离线正运动学示例，再连接设备进行抓取。随附的 [collision_sdk 安装包](wheels/) 仅支持 Linux x86_64（CPython 3.12）和 Windows x64（CPython 3.13）。

## 目录与文档

- [examples/](examples/) 提供[基础控制](examples/basic/)和[扩展抓取](examples/extended/)示例。
- [config/](config/) 保存 Lite1 抓放参数，字段和单位见[配置参考](docs/lite1-configuration.md)。
- [native/lite1_bridge/](native/lite1_bridge/) 包含 Lite1 的 C++ 桥接程序。
- [src/ur3_ghand/](src/ur3_ghand/) 包含 UR3 与 GHand 5 的 Python 控制模块。
- [docs/](docs/README.md) 汇总操作指南、故障排查和测试记录。

## 参与贡献

欢迎通过 [GitHub Issues](https://github.com/gli-sdk/ghand_ur3/issues) 提交问题和功能建议，也欢迎通过 Pull Request 贡献代码。报告问题时，请附上手型、操作系统、SDK 版本、复现命令和错误日志。

## 联系我们

产品咨询与商务合作，请发送邮件至 [info@glitech.com](mailto:info@glitech.com)。

## 致谢与许可证

Lite1 示例使用 `urx` 控制 UR3，通过 GHand C++ SDK 控制灵巧手。

本仓库中的 Python 包采用 [MIT 许可证](https://opensource.org/license/mit)。第三方 SDK 和依赖库遵循各自的许可证。
