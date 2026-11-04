# 文档索引

## 当前 Lite1 流程

- [操作指南](lite1-usage.md)：构建、权限、调手、示教、回位、循环、手部与链路日志。
- [配置参考](lite1-configuration.md)：所有 JSON 字段和当前配置快照。
- [故障排查](lite1-troubleshooting.md)：错误码、原始反馈、保护与恢复边界。
- [项目记录](lite1-project-status.md)：现场进展、测试批次、未解决问题及整理范围。
- [关键故障快照](records/lite1_fault_read_20261104_090529.json)：2026-11-04 只读 AA 过温反馈，保留原文。

当前运行行为以源代码及现场 JSON 为准；文档中的保存值有日期，历史测试通过不代表当前硬件已无故障。

## 旧模块与历史记录

- [G5 / UR3 基础模块](legacy-g5.md)：保留的 Python SDK、URDF 示例及基础遥操映射，不是 Lite1 C++ 接入入口。
- [SDK 接入排查历史](lite1-hardware-check.md)：Python SDK 协议不匹配及早期 C++ 接入过程。
- [最初 A→B 设计](superpowers/specs/2026-11-02-lite1-pick-place-design.md)：历史方案。
- [最初实施计划](superpowers/plans/2026-11-02-lite1-pick-place.md)：历史 Python SDK / A→B 实施记录。
- [C++ 迁移计划](superpowers/plans/2026-11-03-cpp-lite1-integration.md)：历史迁移决策，初始电流不代表当前值。

运行原始数据在本地 `outputs/`，不纳入 Git；其中 `outputs/logs/` 保存整理前的终端日志。仅 `docs/records/` 的选定关键证据随仓库保存。
