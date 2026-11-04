"""保留的 UR3 / G5 Python 控制包。Lite1 使用 examples/basic/lite1_*.py 和外部 C++ SDK，
不通过这里的 GHand Python 类；包版本也不是外部 C++ SDK 的版本。

UR3 机械臂 + G5 灵巧手控制包。

子包：
- ur3_ghand.hand            手·基础控制（G5 SDK）
- ur3_ghand.adaptive_grasp  手·自适应抓取扩展
- ur3_ghand.arm             臂控制 + 协调器
"""

from ur3_ghand.hand import (
    CommType,
    CommunicationError,
    CtrlMode,
    GHand,
    HandStateError,
    JointCommand,
    JointId,
    ProductType,
    TactileSensorId,
    configure_logging,
)
from ur3_ghand.adaptive_grasp import AdaptiveGrasper
from ur3_ghand.arm import HandWithArmSystem, SystemConfig

__all__ = [
    "GHand",
    "CommType",
    "CtrlMode",
    "JointCommand",
    "JointId",
    "ProductType",
    "TactileSensorId",
    "CommunicationError",
    "HandStateError",
    "configure_logging",
    "AdaptiveGrasper",
    "HandWithArmSystem",
    "SystemConfig",
]
