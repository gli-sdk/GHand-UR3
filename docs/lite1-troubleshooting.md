# Lite1 故障与日志排查

先保留当前错误和日志，再处理故障。脚本没有自动清错、设备重启或故障后续跑机制；重复执行不会消除设备故障。

## 读取原始故障

`lite1_pick_place.py --status` 只读，但其 Python 客户端初始化会检查故障，可能在打印完整 JSON 前就退出。
需要完整关节反馈时，可在没有其他 SDK/抓放连接占用设备时直接运行桥接程序。以下命令从仓库根运行，仅发送 status 和 quit：

```bash
GHAND_SDK_CONFIG=/home/jdzhang/workspace/GHand-Cpp-SDK/config   ./build/lite1_hand_bridge --device enx00e04c665f71 <<'EOF'
{"action":"status"}
{"action":"quit"}
EOF
```

网卡名、SDK 目录和 raw socket 权限须与本机配置一致。桥接输出第一行为设备身份，随后为请求响应；此会话未发送运动，退出时不会调用 Stop。
SDK 自带 `examples/tutorial/09_hand_state.cc`（可执行文件 `build/examples/09_hand_state`）也能通过回调打印关节状态、错误名称和角度，约 2 秒后退出。

## 关节错误码

来源：外部 C++ SDK 的 `include/ghand/types/errors.h`，枚举 `JointErrorCode`。当前桥接的 `joints.<name>.error` 使用这些值。
旧 G5 Python 包的错误类型是另一套接口，不要混用。

| 码 | SDK 名称 | 含义 |
| --- | --- | --- |
| 0 | NORMAL | 正常 |
| 1 | MOTOR_HARDWARE_OVERCURRENT | 硬件过流 |
| 2 | MOTOR_CONTINUOUS_CURRENT_HIGH | 持续电流过高 |
| 3 | MOTOR_BUS_OVERCURRENT | 母线过流 |
| 4 | MOTOR_HARDWARE_OVERVOLTAGE | 硬件过压 |
| 5 | MOTOR_HARDWARE_UNDERVOLTAGE | 硬件欠压 |
| 6 | MOTOR_PHASE_LOSS | 缺相 |
| 7 | MOTOR_STALLED | 堵转 |
| 8 | MOTOR_CHIP_OVERTEMPERATURE | 驱动芯片过温 |
| 9 | COMMUNICATION_LOST | 关节通信丢失 |
| 10 | MOTOR_SOFTWARE_OVERVOLTAGE | 软件过压 |
| 11 | MOTOR_SOFTWARE_UNDERVOLTAGE | 软件欠压 |
| 12 | MOTOR_OVERTEMPERATURE | 电机过温 |
| 13 | MOTOR_WINDING_OVERTEMPERATURE | 绕组过温 |

关节 `state`：0=DISABLED（释放驱动力），1=RUNNING，2=STOPPED（停止并保持位置），3=FAULT。
AA 是拇指侧摆，FE 是拇指屈曲。错误码 0 与电流 0% 不能单独证明整手无故障，应同时看 `fault`、关节状态和反馈有效性。

## 常见报错

| 提示 | 含义与下一步证据 |
| --- | --- |
| `Lite1 报告故障` | 整手 fault/critical 位聚合为 true；读取关节错误码。当前 bridge 不输出整手原始故障位，不能保证能从关节码解释所有整手故障 |
| `Hand disconnected` | SDK 报连接丢失；结合网卡 carrier、内核日志判断是否物理掉链，不能仅凭这个提示归因于过温 |
| `Hand feedback missing or older than 500 ms` | 回调反馈缺失或过旧；即使网线在线也可能出现，需要核对启动/运行阶段和 SDK 状态 |
| `Stop not confirmed ... 1500 ms` | Stop 后没在 1.5 秒内取得六关节都为 STOPPED 的新反馈；FAULT 或 DISABLED 也不满足此严格条件。它不等于确认机械运动仍在继续 |
| `THUMB_TMC_AA 保持偏移` | AA 与目标相差超过 3°；检查负载、实际电流和手型，不应只放宽角度阈值 |
| `grasp 未确认` | 模式、电流方向/幅值、最短等待或角度稳定条件未通过；查看具体条件和最后反馈 |
| `UR3 未就绪` / 保护停机提示 | 核对示教器状态和停止原因；脚本不会自动解除保护 |

异常清理可能先打印 Stop 失败，最后才打印原始故障；按阶段和时间核对，避免把后续清理报错当成最初原因。

## 两类监控的边界

- `--hand-log` 复用已有手部连接：保存正常采样、收到的故障、请求/响应和异常。正常采样最多每 0.5 秒一次；通信中断后只能记录历史最后反馈及其年龄。
- `lite1_link_watch.py` 读取 Linux 网卡和内核记录，并追踪根目录新增 `lite1*.log`；不连接 SDK、不检测物体、不自动停机。日志时间是电脑采集时间。
- 当前没有 AA 的独立实时温度字段。SDK `HandData.temperature` 定义为手背温度，且当前 bridge 未输出它；不能将手背温度当成 AA 电机温度。
- 同时采集时先启动链路监控，再在另一个终端运行带 `--hand-log` 的短批测试；命令见 [操作指南](lite1-usage.md)。

## 故障恢复

过温时先支撑/放稳物体，在现场按厂家流程解除负载并冷却。SDK 的 `DisableHand()` 与 `Stop()` 不同，禁用驱动可能使夹持物掉落。
`ClearFault()` 是清故障请求，不能修复仍存在的过热或机械阻挡；需重新读取状态确认结果。
当前 bridge 没有暴露 DisableHand/ClearFault 命令，脚本也不会自动调用它们。SDK 通用公共接口中未找到 Reboot；固件升级的复位流程不用于普通故障恢复。
通信断开后软件无法保证 Stop 送达。切勿把重连、清错成功或日志无报错当作现场状态已经确认。
已知现场故障和原始证据见 [项目记录](lite1-project-status.md)。
