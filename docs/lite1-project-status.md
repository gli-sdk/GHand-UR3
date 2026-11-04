# Lite1 固定点抓放项目记录

配置快照/记录日期：2026-11-04。当前以 UR3 + GHand Lite1 / C++ SDK 3.1.0 为工作主线。

## 文件入口

| 文件 | 用途 |
| --- | --- |
| `config/lite1_pick_place.json` | 现场 A 位姿、预抓手型、运动和电流参数 |
| `examples/basic/lite1_pick_place.py` | 示教、自动低速回 A、同点抓放循环、单独张手 |
| `examples/basic/lite1_cpp.py` | 持久 C++ 连接、手型/模式/电流/稳定性检查 |
| `examples/basic/lite1_ur.py` | UR3 状态包解析和运动连接 |
| `examples/basic/lite1_telemetry.py` | 可选 JSONL 手部状态和故障记录 |
| `examples/basic/lite1_link_watch.py` | 只读 Linux 链路/内核/运行日志监控 |
| `native/lite1_bridge/` | SDK 3.1.0 桥接源码及 CMake 配置 |
| `tests/test_lite1*.py` | 不连接设备的回归测试 |
| `docs/records/` | 纳入版本管理的关键故障证据 |

SDK 为仓库外依赖 `/home/jdzhang/workspace/GHand-Cpp-SDK`。本次保存不修改、复制或提交该 SDK。
现有 `build/` 可执行文件保留在本地，不纳入 Git；重编译后需重新设置 raw socket capabilities，见 README。

## 已完成的流程

预抓手型就位后示教 A，保存控制器返回的六维工具位姿及手型；启动时先低速从局部测试区域回 A。
每轮 A 抓取 → 抬升 → A 放回 → 张手 → 抬升。`x_offset_m` 为历史字段，当前不使用。
拇指 AA 保持位置模式，其他五个屈曲关节在抓取时切到电流模式；稳定判据通过后继续运动。
模式、反馈时效、故障及侧摆偏差检查仍生效。故障时停止并退出，不自动清错或重启循环。

## 保存时的现场配置

当前 clearance_m=0.10 m；arm_velocity=0.8 m/s；arm_acceleration=0.8 m/s²。
手部位置速度 15%；张手/释放电流上限 20%；五个屈曲抓取电流均为 +10%；抓取时 AA 保持上限 10%。
AA 目标 75°；grasp_wait_s=1.0 s；抓取稳定窗口 0.5 s；张手稳定窗口 0.5 s。
这些值由用户现场调整，本次原样保存，尚不能据此声明长时间热稳定。

## 耐久测试与未解决问题

- 用户估计此前已完成约 1000 次，该数字不是精确计数。
- `outputs/logs/lite1_4000_20261103_151840.log` 完整完成 165 次，第 166 次电流抓取阶段失联。15:38:25 内核同时记录网卡 carrier off；物理掉链原因未最终定位。
- `outputs/logs/lite1_4000_cycles.log` 完整完成 966 次，第 967 次释放阶段报告故障，并在 Stop 确认时超时。
- 2026-11-04 09:05:29 的只读反馈确认 AA 错误码 12（MOTOR_OVERTEMPERATURE）、状态 FAULT、反馈电流 0%。证据见 [原始反馈](records/lite1_fault_read_20261104_090529.json)。这不是故障发生瞬间的记录，不能确定故障与掉链的先后因果。
- 此前还观察到 FE 错误码 7（MOTOR_STALLED）。没有依据将所有中断归为同一原因。
- SDK 的 STOPPED 表示停止并保持位置，不等于禁用驱动；脚本的 Stop 确认要求六关节均为 STOPPED，故障关节可能维持 FAULT 而导致确认超时。
- 当前没有独立 AA 温度数据，没有自动冷却/禁用驱动/清错/重启机制。现有日志记录的是已收到的反馈；断连后只能保留最后一次反馈。
- 连续 5000 次尚未验收。历史批次只作分别记录，不能把估计数当作精确总计。

## 本次仓库整理范围

删除未提交的 Pico 演示、UR3 Isaac 遥操仿真脚本及生成的 USD 资源和辅助链接。
恢复已跟踪的 Pico 映射参数和 G5 安装位姿到 HEAD；此前已提交的基础映射模块及通用 G5/UR3 代码保留。
历史 Lite1 日志归档到本地 `outputs/logs/`，其他 `outputs/` 证据保留；关键 AA 故障记录另存 `docs/records/` 随代码提交。
旧设计文档位于 `docs/superpowers/`，只作为历史记录；当前行为以 README、代码和本文件为准。
整理只涉及文件、离线验证和 Git 保存，不启动硬件或监控。

## 当前操作文档

完整命令见 [操作指南](lite1-usage.md)，字段解释见 [配置参考](lite1-configuration.md)，错误码和恢复边界见 [故障排查](lite1-troubleshooting.md)。
