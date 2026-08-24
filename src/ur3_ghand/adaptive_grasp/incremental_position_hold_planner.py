import math
from typing import Optional

from ur3_ghand.hand import JointId, TactileSensorId

from .config import AdaptiveGraspConfig
from .object_profile import ObjectProfile
from .position_hold_planner import ForceDecision, ForceDecisions, JointAngles
from .tactility import TactileAnalysis
from .utils import JOINT_TO_FINGER


class IncrementalPositionHoldPlanner:
    """Open-loop incremental position hold for very stiff objects.

    Instead of closing a per-finger force-error loop, this planner increases
    joint angles by a fixed step each cycle until the total normal force reaches
    the caller-supplied target. Contact loss (a sudden force drop) stops the
    increment and lets the safety monitor escalate to a fault release.
    """

    def __init__(
        self,
        config: AdaptiveGraspConfig,
        profile: Optional[ObjectProfile],
        contact_joint_angles: Optional[JointAngles] = None,
    ):
        self.config = config
        self.profile = profile
        self.contact_joint_angles = dict(contact_joint_angles or {})
        self._previous_total_fz: Optional[float] = None

    def compute(
        self,
        analysis: TactileAnalysis,
        current_angles: JointAngles,
        target_force_n: Optional[float] = None,
    ) -> ForceDecisions:
        total_fz = sum(analysis.finger_fz.values())
        target_force = self._resolve_target_force(target_force_n)
        speed, torque = self._resolve_speed_and_torque()

        try:
            if self._is_contact_lost(total_fz):
                return self._hold_decisions(current_angles,
                                            speed=100,
                                            torque=torque)

            if total_fz >= target_force:
                return self._hold_decisions(current_angles,
                                            speed=100,
                                            torque=torque)

            next_angles = self._increment_angles(current_angles)
            return self._hold_decisions(next_angles,
                                        speed=speed,
                                        torque=torque)
        finally:
            self._previous_total_fz = total_fz

    def _resolve_target_force(self, target_force_n: Optional[float]) -> float:
        if target_force_n is not None:
            return target_force_n
        if self.profile is not None:
            return self.profile.stiff_object_target_force
        raise ValueError(
            "target_force_n is required for stiff_position hold mode when no ObjectProfile is provided"
        )

    def _resolve_speed_and_torque(self) -> tuple[int, int]:
        if self.profile is None:
            return 95, 95

        speed = self.profile.stiff_object_hold_speed
        if speed is None:
            speed = 95

        torque = self.profile.stiff_object_hold_torque
        if torque is None:
            torque = 95

        return int(speed), int(torque)

    def _is_contact_lost(self, total_fz: float) -> bool:
        if self._previous_total_fz is None:
            return False
        if self._previous_total_fz <= 0.0:
            return False
        threshold = self._previous_total_fz * (
            1.0 - self.config.stiff_object_force_drop_ratio)
        return total_fz < threshold

    def _increment_angles(self, current_angles: JointAngles) -> JointAngles:
        step = self._step_rad()
        max_delta = self._max_delta_rad()
        next_angles = dict(current_angles)

        for joint_id, angle in current_angles.items():
            if not self._is_active_joint(joint_id):
                continue
            base = self.contact_joint_angles.get(joint_id, angle)
            current_delta = abs(angle - base)
            new_delta = min(current_delta + step, max_delta)
            next_angles[joint_id] = base + new_delta

        return next_angles

    def _step_rad(self) -> float:
        if self.profile is not None:
            return self.profile.stiff_object_step_rad
        return math.radians(0.2)

    def _max_delta_rad(self) -> float:
        if self.profile is not None:
            return self.profile.stiff_object_max_delta_rad
        return math.radians(5.0)

    def _is_active_joint(self, joint_id: JointId) -> bool:
        finger = JOINT_TO_FINGER.get(joint_id)
        if finger is None:
            return False
        return finger in self.config.active_fingers

    def _hold_decisions(
        self,
        angles: JointAngles,
        *,
        speed: int,
        torque: int,
    ) -> ForceDecisions:
        target_angles = {
            joint_id: angles[joint_id]
            for joint_id in self._active_joints() if joint_id in angles
        }
        return {
            finger:
            ForceDecision(
                control_u=0.0,
                next_torque=torque,
                target_angles=target_angles,
                is_fragile_mode=False,
                near_limit=False,
                next_speed=speed,
            )
            for finger in self.config.active_fingers
        }

    def _active_joints(self) -> set[JointId]:
        return {
            joint_id
            for joint_id, finger in JOINT_TO_FINGER.items()
            if finger in self.config.active_fingers
        }
