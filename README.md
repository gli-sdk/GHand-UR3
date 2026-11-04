# ur3_ghand

当前主线是 **UR3 + GHand Lite1（L1）固定点抓放**，使用外部 **GHand C++ SDK 3.1.0** 和现场固件 V1.4.0。原 G5 Python 控制包、URDF 工具及已提交的基础映射模块保留，入口见 [旧 G5 / UR3 模块说明](docs/legacy-g5.md)。

现场已完成连接、示教和多批同点抓放；曾出现掉链、堵转及拇指 AA 过温。连续 5000 次及新电流参数的热稳定性尚未验收，详见 [项目记录](docs/lite1-project-status.md)。

## 文档入口

| 文档 | 内容 |
| --- | --- |
| [操作指南](docs/lite1-usage.md) | SDK 桥接构建、权限、示教、执行、双终端日志、离线测试 |
| [配置参考](docs/lite1-configuration.md) | 全部 JSON 字段、单位、电流目标与上限、配置生效时机 |
| [故障排查](docs/lite1-troubleshooting.md) | SDK 原始反馈、错误码、过温/堵转、掉链、Stop 超时 |
| [项目记录](docs/lite1-project-status.md) | 文件职责、保存时参数、测试批次和未解决事项 |
| [文档索引](docs/README.md) | 当前说明、原 G5 模块和历史设计的适用范围 |

## Lite1 运行流程

```text
启动：预抓张手 → 原地抬高 → 高处对齐 A → 低速下降到 A
循环：A 上方 → 预抓张手 → A 抓取 → A 上方 → A 放回释放 → A 上方
```

只示教 A。抬升沿基座 Z，循环中保持 XY 和姿态。启动回位最高 0.03 m/s、0.1 m/s²，限制在局部测试区域；它没有障碍物检测功能。每轮成功完成最后抬升后才计数。

AA 始终使用位置保持：张手/释放使用 `hand_current` 上限，抓取使用 `thumb_hold_current_pct` 上限。其余五个屈曲关节抓取时按 `grasp_currents_pct` 电流目标闭合。SDK 的 Stop 是停止并保持位置，不等于卸力；当前脚本没有自动清错、冷却或重启机制。

## 快速入口

所有命令从仓库根目录运行。先按 [操作指南](docs/lite1-usage.md) 安装 `urx`、构建 bridge 并设置 EtherCAT 权限。现场配置位于 [lite1_pick_place.json](config/lite1_pick_place.json)，换设备或更改手型后重新示教。

```bash
# 离线查看路径，不连接设备
python examples/basic/lite1_pick_place.py

# 只读状态：分别连接手或机械臂
python examples/basic/lite1_pick_place.py --status
python examples/basic/lite1_pick_place.py --arm-status

# 以下命令会驱动手：先调手，再示教 A
python examples/basic/lite1_pick_place.py --hand-test
python examples/basic/lite1_pick_place.py --teach

# 会驱动机械臂和手；从一轮开始
python examples/basic/lite1_pick_place.py --execute --cycles 1
```

`--open-hand` 单独张手；`--cycles 0` 持续循环；`--hand-log PATH` 在执行期间记录手部反馈。故障状态下 `--status` 可能只显示总故障提示，读取具体错误见 [故障排查](docs/lite1-troubleshooting.md)。

链路监控由用户在另一个终端手动启动，不连接 SDK：

```bash
python examples/basic/lite1_link_watch.py "outputs/lite1_monitor_$(date +%Y%m%d_%H%M%S)"
```

默认记录一小时，Ctrl+C 退出。它采集 Linux 链路及日志，不提供自动停机或温度保护。

## 仓库结构

```text
config/lite1_pick_place.json   现场抓放配置
examples/basic/lite1_*.py     Lite1 抓放、手部协议、UR3 反馈和日志
native/lite1_bridge/          C++ SDK 桥接源码与 CMake
tests/test_lite1*.py         离线回归测试
docs/                       使用说明、历史记录和关键故障证据
src/ur3_ghand/               保留的 G5 控制、UR3 工具和基础映射
URDF/、wheels/              旧 G5 / UR3 资源与匹配平台的依赖包
build/、outputs/            本地构建与运行产物，不纳入 Git
```

原始历史日志在本地 `outputs/logs/`；关键故障快照在 `docs/records/` 随代码保存。`.gitignore` 同时忽略根目录 `lite1*.log`、Python 缓存和打包产物。

## 验证

构建 bridge 后执行以下离线测试，不连接真实设备：

```bash
python -m unittest discover -s tests -p 'test_lite1*.py' -v
```

Lite1 示例和配置从仓库运行；当前 Python 包的 wheel 不包含 Lite1 bridge、示例、现场配置或外部 C++ SDK。
