# Lite1 操作指南：A 点循环抓放（C++ SDK 3.1.0）

入口 `examples/basic/lite1_pick_place.py` 通过常驻 C++ 子进程调用 **GHand-Cpp-SDK V3.1.0**，
UR3 使用 `urx` 生成运动指令，并由项目内 `lite1_ur.py` 接收状态反馈。使用现场已验证的新固件及 C++ SDK 配置，不依赖 GHand Python SDK。
现场已验证连接及同点循环抓放；长时间测试出现过物理掉链、拇指堵转和 AA 过温，尚未完成连续 5000 次验收。保存的配置是现场调试值，不代表长期连续运行额定参数。

控制方式：预抓/释放时六个主动关节均为位置控制；抓取时使用 `CUSTOM`，
拇指侧摆 `THUMB_TMC_AA` 保持位置，其余五个屈曲关节使用 `CURRENT` 电流控制。
电流是 SDK 的有符号百分比，**不是 Nm 或指尖力设定**。闭合方向需要现场验证。

循环阶段只使用示教点 A 和 A 上方的 waypoint，沿基座 Z 抬高 `clearance_m`，保持 X、Y 和姿态不变；启动自动回位阶段会调整位置和姿态：

```text
A 上方 → 预抓张手 → A 抓取 → A 上方 → A 释放 → A 上方
--cycles 1 = 同一点抓取、抬升、放回一次；0 = 持续循环。
```

## 构建桥接

以下命令从仓库根目录执行。先安装 `urx`：`python -m pip install urx`。

在仓库根目录编译桥接程序（SDK 应已编译，含 `build/libghand.so.3.1.0`）：

```bash
cmake -S native/lite1_bridge -B build -DGHAND_SDK_ROOT=/home/jdzhang/workspace/GHand-Cpp-SDK
cmake --build build -j2
```

配置文件是 [`config/lite1_pick_place.json`](../config/lite1_pick_place.json)。全部字段、单位和电流模式说明见 [配置参考](lite1-configuration.md)。

EtherCAT 需要 **桥接可执行文件**具备 raw socket 权限。若网卡在线但报 adapter 初始化失败，
可在本机给这个已编译程序授权（重新编译后需重新设置）：

```bash
sudo setcap cap_net_raw,cap_net_admin+ep "$(realpath build/lite1_hand_bridge)"
python examples/basic/lite1_pick_place.py --status
```

`--status` 只连接和读取设备/关节状态，不调用运动或 Stop；初始化发现故障时会报错退出，可能只显示总故障提示。具体错误码的读取方式见 [故障排查](lite1-troubleshooting.md)。
UR3 可单独只读检查：`python examples/basic/lite1_pick_place.py --arm-status`。
本地反馈兼容层支持现场 47-byte RobotModeData，按完整包长度跳过版本消息，
首次有效反馈最多等待 5 秒；运行中 2 秒无有效反馈即报错退出，不自动重发运动命令。
字段布局参照 [UR 官方 Primary/Secondary 接口说明](https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/primary-secondary-guide.html)。
## 示教与执行

首次调试按以下顺序：

1. 编辑配置中的手型和待调电流，运行 `--hand-test`。输入 `p` 位置控制到预抓手型，
   `g` 电流抓取，`o` 位置控制释放，`s` 读取状态，`q` 停止并退出。
   每次动作重读配置，可在另一终端修改参数；该入口不连接 UR3。
   修改手型后应先执行 `p`，再执行 `g`；所有抓取电流必须先设为已确认方向的非零整数。
2. 运行 `--teach`。**此命令会先驱动手到预抓手型并保持**；
   然后用示教器摆好 A 的位置与朝向，退出自由驱动，停止示教器程序，按回车保存 A 的位置、姿态和预抓手型。
   脚本不驱动机械臂示教。保存后停止手部控制。修改预抓手型后必须重新示教。
3. 预览路径，物体放在 A，确保启动回位通道无障碍。`--execute` 会先自动低速回到 A，无需手动精确对齐起点：预抓张手 → 保持当前姿态原地抬到不低于 A 上方 waypoint 的高度 → 在该高度对齐 A 的 XY 和姿态 → 下降到 A。已在 A 时跳过回位运动。

   启动回位速度不超过 0.03 m/s、加速度不超过 0.1 m/s²（配置速度更低时使用更低值）；循环仍使用原来的 `arm_velocity` / `arm_acceleration`。自动回位只允许从 A 上方 waypoint 周围 0.25 m 内、且不低于 A 下方 0.01 m 的测试区域启动。这是固定路径，不提供障碍物检测；超出范围、保护停机、正在运行其他程序、反馈异常或运动超时会停止，不自动解锁或重试。

   每轮结束后打印 `完整完成：N/总次数`；启动回位不计入抓放次数，失败的半轮也不计数。
   先抓起、放回一次，再增加次数；每轮都在同一点抓放。旧配置的 `x_offset_m` 不再使用。

```bash
# 单独张手：使用 open_angles_deg，保留侧摆角度，不连接 UR3
python examples/basic/lite1_pick_place.py --open-hand
python examples/basic/lite1_pick_place.py --hand-test
python examples/basic/lite1_pick_place.py --teach
python examples/basic/lite1_pick_place.py
python examples/basic/lite1_pick_place.py --execute
python examples/basic/lite1_pick_place.py --execute --cycles 10
# 持续在 A 点抓起、抬升、放回，Ctrl+C 结束
python examples/basic/lite1_pick_place.py --execute --cycles 0
```

UR 位姿是 `[x,y,z,rx,ry,rz]`：米和旋转向量弧度，非 RPY。
脚本沿用控制器当前工具坐标设置，只读取位姿，不读取、设置或核对 TCP 偏置；示教后保持该设置不变。
运动速度使用配置中的 `arm_velocity`，A 上下的运动空间需留空，物体位于 A。
抓取需要模式/使能正确、无故障、拇指侧摆距示教角度不超过 3°，五个屈曲关节反馈电流方向正确且达到最低阈值，
六个主动关节角度在连续窗口内稳定后才抬升。任何模式、电流或侧摆条件失效都会重置稳定窗口。
张手和释放后也等待六个关节连续稳定，再进行下一段机械臂运动；每次输出侧摆目标、实测角度和偏差。
每轮都发送配置中的固定 A 位姿及固定手型，不把实际偏差作为下一轮的目标。
机械臂升降中继续检查模式、使能、故障和侧摆偏差；保持期间侧摆超过 3° 仍立即报错。
报错标注当前动作阶段，超时输出未满足条件及停止前的最后反馈。
如果物体放下后位置发生变化，需要定位挡块/治具或测量后重新定位；固定目标无法消除物体位移。
这是**夹持稳定的简化判据，没有物体存在、抓牢或防滑检测**；空抓触及机械限位也可能稳定。
位置保持是有电流上限的主动伺服，不是机械锁；配置中的侧摆保持上限仍需实测，不能保证保持能力或热稳定性。
Ctrl+C 或异常会尝试停止臂和手并断开，不自动张手或回 A；若通信中断，软件无法保证停止送达。

## 两类运行日志

可选手部状态日志（由用户手动启动，示例为 20 次短批测试）：

```bash
run_tag="$(date +%Y%m%d_%H%M%S)"
python -u examples/basic/lite1_pick_place.py --execute --cycles 20 \
  --hand-log "outputs/lite1_hand_${run_tag}.jsonl" \
  2>&1 | tee "lite1_test_${run_tag}.log"
```

`--hand-log` 只与 `--execute` 一起使用，复用现有 C++ bridge 连接；不会另开 SDK 连接或后台轮询。
JSONL 每行包含带时区的时间：正常状态最多每 0.5 秒一条（采样依赖现有状态查询），每次收到故障反馈立即记录。
记录六关节的角度、实际电流百分比、模式、状态和原始错误码，以及按 SDK 3.1.0 解码的错误名称；
也记录会话配置、张手/抓取/停止命令与响应、通信异常、执行报错阶段，以及报错时最后一次成功反馈和其年龄。
错误码 8/12/13 分别是驱动芯片/电机/绕组过温。
断连后的最后反馈是历史数据，不能代表断连后的实时状态；未收到的瞬时故障无法凭空补录。
当前桥接没有提供独立 AA 温度数值或整手原始故障位，因此日志不包含 AA 温度曲线或完整整手故障位解码。
不改变任何电流、保护阈值或停止逻辑。日志路径必须是新文件，防止覆盖之前证据；
启动时文件无法创建会在连接设备前退出，运行中写盘失败会明确告警并停止记录，继续保留设备停止流程。
此日志与链路监控独立，可按时间对齐 `carrier off` 与手部反馈；已有抓放进程不会因修改文件自动启用日志。

链路监控在另一个终端手动启动；不连接 SDK、不控制机械臂或手：

```bash
python examples/basic/lite1_link_watch.py "outputs/lite1_monitor_$(date +%Y%m%d_%H%M%S)"
```

输出目录须是新目录。默认监控一小时，Ctrl+C 停止。每秒采集网卡载波和新增的根目录 `lite1*.log`，
每 10 秒读取网卡硬件错误计数与内核事件；日志时间可与 `--hand-log` 对齐。
脚本依赖 Linux 的 `ip`、`ethtool`、`journalctl` 及当前账户对应的只读权限。
历史运行日志已归档到 `outputs/logs/`，故障快照和旧监控记录仍保存在 `outputs/`；这些运行数据不自动提交 Git。

## 离线验证

离线验证（先编译 bridge；不会连接设备）：

```bash
python -m unittest discover -s tests -p 'test_lite1*.py' -v
```

历史 SDK 排查见 [接入记录](lite1-hardware-check.md)。当前测试结论见 [项目记录](lite1-project-status.md)。
