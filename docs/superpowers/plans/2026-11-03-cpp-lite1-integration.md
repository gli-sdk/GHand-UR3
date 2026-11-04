# C++ SDK 3.1.0 Lite1 integration

> 历史设计/实施记录，保留当时决策。当前为 C++ SDK 3.1.0、同点 A 循环、无 TCP 偏置核验；当前操作和配置见 [文档索引](../../README.md)。

User confirmed the new firmware works with GHand-Cpp-SDK 3.1.0 and asked to connect the existing pick/place flow. Grip angles and signed currents remain uncalibrated.

- Keep UR3 motion and path derivation in Python. A persistent C++ subprocess owns the EtherCAT connection using the already built SDK library.
- JSON-line requests: status, open, grasp, stop, quit. Open uses POSITION; grasp uses CUSTOM with thumb AA held in POSITION and five flexion joints in CURRENT. All active joints explicitly RUNNING.
- Zero grasp-current defaults prevent accidental uncalibrated grasp. No motion is executed during integration validation.
- Teach opens into the configured pregrasp pose, keeps the hand session alive while the user jogs UR3, then reads A on Enter. Store that hand pose with A and reject execution after geometry changes.
- Validate native command construction offline against the actual C++ types; test Python subprocess errors, stale/mode-mismatched feedback, and sequence aborts.
- Build against the existing SDK, update the relocated repo, and run the tests there. Do not edit the SDK checkout.
