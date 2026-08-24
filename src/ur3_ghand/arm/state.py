from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import time
from typing import Any, Sequence


Pose6 = list[float]
JointAngles = tuple[float, float, float, float, float, float]


class PipelineState(str, Enum):
    IDLE = "idle"
    READY = "ready"
    TARGET_RECEIVED = "target_received"
    PLANNING = "planning"
    MOVING_TO_GRASP = "moving_to_grasp"
    GRASPING = "grasping"
    GRASP_HOLD = "grasp_hold"
    LIFTING = "lifting"
    LIFT_HOLD = "lift_hold"
    PLACING = "placing"
    MOVING_TO_PLACE = "moving_to_place"
    PLACING_OBJECT = "placing_object"
    LIFT_AWAY = "lift_away"
    RELEASING = "releasing"
    MOVING_TO_ORIGIN = "moving_to_origin"
    COMPLETED = "completed"
    ERROR = "error"
    STOPPED = "stopped"


@dataclass
class PoseJointSolveResult:
    """Result of solving a TCP pose to UR joint angles."""

    success: bool
    joints: JointAngles | None = None
    error: str | None = None


@dataclass
class PipelineStateManager:
    """In-memory pipeline state for the vision side to query."""

    state: PipelineState = PipelineState.IDLE
    message: str = ""
    target_tcp_pose_in_robot_base: Pose6 | None = None
    lifted_tcp_pose_in_robot_base: Pose6 | None = None
    execute_arm_hardware: bool | None = None
    execute_hand_hardware: bool | None = None
    error: str | None = None
    updated_at: float = field(default_factory=time.monotonic)

    def set_state(
        self,
        state: PipelineState,
        message: str = "",
        error: str | None = None,
    ) -> None:
        self.state = state
        self.message = message
        self.error = error
        self.updated_at = time.monotonic()

    def set_target_poses(
        self,
        target_pose: Sequence[float],
        lifted_pose: Sequence[float],
    ) -> None:
        self.target_tcp_pose_in_robot_base = [float(value) for value in target_pose]
        self.lifted_tcp_pose_in_robot_base = [float(value) for value in lifted_pose]
        self.updated_at = time.monotonic()

    def snapshot(self) -> dict[str, object]:
        return {
            "state": self.state.value,
            "message": self.message,
            "target_tcp_pose_in_robot_base": self.target_tcp_pose_in_robot_base,
            "lifted_tcp_pose_in_robot_base": self.lifted_tcp_pose_in_robot_base,
            "execute_arm_hardware": self.execute_arm_hardware,
            "execute_hand_hardware": self.execute_hand_hardware,
            "error": self.error,
            "updated_at": self.updated_at,
        }
