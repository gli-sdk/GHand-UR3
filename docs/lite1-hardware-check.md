# Lite1 SDK 接入记录

> 以下保留接入时的历史记录，其中“尚未实测”“默认电流 0”和 A→B 方案已被后续工作替代。当前状态见 [Lite1 项目记录](lite1-project-status.md)。

## 历史：C++ 接入初期（2026-11-03）

用户确认新固件使用 C++ SDK V3.1.0，SDK 工程中已测试可连接和控制。
本项目因此改用 `/home/jdzhang/workspace/GHand-Cpp-SDK` 的 V3.1.0 分支（`fea1c81`），
链接已有 `libghand.so.3.1.0`；没有改动 SDK 工程或用户的示例。
下文关于不兼容的结论仅对应当时检查的 **Python SDK**，不适用于当前 C++ 组合。

新入口通过常驻 JSON-line 桥接进程使用官方 `Master::Create`、`Connect`、`MoveJoints`、`Stop` 和 `Disconnect`。
预抓使用 POSITION；抓取使用 CUSTOM，拇指 AA 位置保持，其他五个屈曲关节 CURRENT。
所有运动命令显式设置 RUNNING，反馈包含控制模式、状态、故障与更新时效检查。
默认抓取电流为 0，禁止实际抓取；角度、方向和电流由用户后续调试。
示教入口先保持预抓手型，再等待用户摆好 UR3 后读取 A 的位置和姿态；执行入口已切换到 C++ bridge。
按用户要求，示教和执行均使用 `urx.getl(wait=True)` 读取六维位姿，不依赖 `tcpOffset*` 字段或 `tcp_offset` 配置。

已完成桥接编译和离线测试。只读连接尝试返回 `connect ... transport_error code=-2`，
网卡 `enx00e04c665f71` 在线；新可执行文件无 Linux capabilities，当前 sudo 需要密码，
因此尚未在本项目中复验实机连接。权限配置及操作顺序见 README。
本轮未发送手指或机械臂运动命令。

## 历史：Python SDK 实机检查（2026-11-02）

## 已确定的操作流程

先调好预抓手型（拇指侧摆到对掌位置，屈曲关节张开），保持该手型，用示教器调整 UR3 并记录 A。
B 由 A 沿基座 X 平移，姿态不变，上方各一个 waypoint。到 A 后以可调力矩/电流抓紧，搬运中保持，B 点释放。
用户已同意从 SDK 3.1.0 改用 V2.2.2 进行验证。

## 现场事实

- 接口：`enx00e04c665f71`。
- 设备名：GHand Lite 1；左手；固件 V1.4.0。
- EtherCAT 从站名 GHand_Lite_1；vendor 0x4d8 / product 0x1 / revision 0x1。
- SDK 3.1.0 读取反馈失败：预期 138 字节，实际 650。
- 当前 SDK README.zh.md:32–39 明确要求 Lite1 使用 SDK 2.x，保留的类型不代表 3.1.0 兼容。
- 独立导出 `refs/tags/V2.2.2`（commit `30cb6cbda2683cae09a9a4aff7e3762c8176b52f`）到 `/tmp/ur3-lite1-sdk-v2.2.2`；该标签内部 `__version__` 实际仍为 2.2.1。
- V2.2.2 标签读取反馈也失败：预期 1168 / 1324 字节，实际 650。
- 没有修改 SDK 安装、刷写固件或发送关节运动命令。SDK 连接、读取后均已关闭。

## 只读 PDO 映射证据

Tx assignment 0x1c13 返回 18 个 PDO。
已读到 0x1a00 的手状态头为 176 bits（22 bytes），0x1a01–0x1a0b 每个关节 80 bits（10 bytes）。
这与 3.1.0 的 28-byte header / 10-byte joint、V2.2.2 的 4-byte header / 8-byte joint 均不一致。
0x1a0c 为 16 bits；0x1a0d 为 960 bits；0x1a0e–0x1a0f 为 792 bits。
读取 0x1c12 Rx assignment 未成功。没有依据这些未完整解释的映射构造控制帧，也没有截断反馈绕过检查。

## 当时的后续需求（已由上述 C++ 接入方案替代）

需要这只 Lite1 V1.4.0 对应的 EtherCAT 协议/ESI 和配套 SDK，或厂家确认的固件与 SDK 组合。
先恢复准确的角度、状态和故障反馈，再小幅验证侧摆和闭合方向。
V2.2.2 公共 `move_joints(joints, mode)` 统一指定模式，不提供 3.1.0 的 CUSTOM 接口；
不能直接假设它支持“拇指侧摆位置保持 + 其余关节力矩控制”的同时混合控制。

原抓放脚本的实机入口已暂停，离线路径预览和只读 A 记录保留。

## 其他分支检查

已比较本地保存的全部 origin 分支的 EtherCAT 布局、Lite1 配置及相关提交历史。
另通过 `git ls-remote` 查询官方 GitHub 镜像当前 6 个分支：V2.2.3、V3.0.0、V3.1.0、master、pan_add_tactileDisplay、pan_add_timestamp；其中 master 的新提交 `663cc55` 原本不在本地，已下载到 `/tmp/ur3-lite1-sdk-branch-check.git` 独立检查，其余五个提交本地已有。
Gitee 在线列表两次读取均遇到 TLS 握手失败，因此不能排除 Gitee 上存在本地尚未获取的分支。

| 分支 / 提交 | 发现 | 对当前硬件的判断 |
| --- | --- | --- |
| `pan_fix_l1pdo` / `0431a06` | 将 Lite1 关节反馈改为 6 bytes；手头部 4 bytes，11 关节和五指触觉，默认总长 1302 bytes | 不符合设备 22-byte 头部 / 10-byte 关节 |
| `V2.2.3`、`slj_add_Moment` | 同一类 Lite1 6-byte 关节布局 | 仍不匹配 |
| `wang_test_l1_comm` / `614c1d5` | 专门的 L1 三协议测试，明确 Tx=1302 bytes / Rx=36 bytes；README 说明测试对象固件尚未接入关节桥接 | 有通信测试，不能据此认定可控制当前手 |
| `pan_fix_protocol`、`wang_test_protocol`、V3.0/V3.1 分支头部 | 28-byte 手状态头、10-byte 关节 | 手状态头部不匹配 |
| V3.0 系列历史 `b4ec8d9`（`d2045f3` 的父提交） | 22-byte 手状态头、10-byte 关节 | 两项与设备映射一致，是进一步适配的候选；默认触觉仍为每指 80 组，不是可直接使用的 650-byte 布局 |

历史变化证据：`d2045f3` 把 `<H6s6s6sh`（22 bytes）改成 `<H6s12s6sh`（28 bytes）。
本轮仅检查代码与远程分支，没有再次连接设备或发送运动命令。
