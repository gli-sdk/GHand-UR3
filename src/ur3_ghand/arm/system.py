from __future__ import annotations

from dataclasses import dataclass
import logging
import math
import time
from typing import Any, Sequence

import urx
from ur3_ghand.hand import (
    CommType,
    CommunicationError,
    GHand,
    HandStateError,
    JointCommand,
    JointId,
    ProductType,
)

from ur3_ghand.adaptive_grasp.adaptive_grasp_manager import (
    AdaptiveGrasper,
    build_adaptive_grasp_components,
)
from ur3_ghand.adaptive_grasp.demo_config import build_demo_runtime_config

from .kinematics import (
    lifted_pose_in_robot_base,
    move_to_tcp_pose,
    solve_pose_joints_from_current,
    wait_arm_move_completed,
)
from .state import PipelineState, PipelineStateManager

_logger = logging.getLogger("hand_with_arm.system")


HAND_OPEN_JOINT_SPECS = (
    (JointId.THUMB_MCP, 0),
    (JointId.THUMB_TMC_FE, 0),
    (JointId.THUMB_TMC_AA, 20),
    (JointId.THUMB_TMC_PS, 0),
    (JointId.FF_PIP, 0),
    (JointId.FF_MCP, 0),
    (JointId.FF_MCP_AA, 0),
    (JointId.MF_PIP, 0),
    (JointId.MF_MCP, 0),
    (JointId.RF_PIP, 0),
    (JointId.RF_MCP, 0),
    (JointId.LF_PIP, 0),
    (JointId.LF_MCP, 0),
)


@dataclass
class SystemConfig:
    """Configuration for the combined arm + hand grasp system."""

    robot_ip: str = "192.168.1.101"
    tcp_pose_in_ee_link: Sequence[float] = (
        0.11, 0.0125, -0.021651, 1.583515, 0.914243, 1.583515
    )
    arm_origin_pose: Sequence[float] = (
        0.0, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0
    )

    grasp_object: str = "plastic_cylinder"  # 物体材质，对应 demo_config.DEMO_SCENES
    lift_distance_m: float = 0.05
    approach_distance_m: float = 0.0  # >0: approach pick from above via intermediate waypoint
    place_hold_s: float = 15.0
    grasp_hold_time_s: float = 90.0

    arm_acc: float = 0.8
    arm_vel: float = 0.8

    run_arm: bool = True
    run_hand: bool = True

    # EtherCAT network interface name ("" = auto-scan, or specify e.g. "enx00e04c665f71")
    hand_interface: str = "auto"


class HandWithArmSystem:
    """High-level coordinator for a UR arm + G5 dexterous hand."""

    def __init__(self, config: SystemConfig | None = None) -> None:
        self.config = config or SystemConfig()
        self._state = PipelineStateManager()
        self._rob: urx.Robot | None = None
        self._hand: GHand | None = None
        # Grasper is created lazily in _connect_hand_and_grasper() because it
        # needs an already-connected hand instance and a runtime config.
        self._grasper: Any | None = None

    def snapshot(self) -> dict[str, object]:
        return self._state.snapshot()

    @property
    def connected(self) -> bool:
        return self._state.state == PipelineState.READY

    @property
    def state(self) -> str:
        """Return the current pipeline state as a string."""
        return self._state.state.value

    def __enter__(self) -> HandWithArmSystem:
        if not self.connect():
            error = self._state.error or "Connection failed"
            raise RuntimeError(error)
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.disconnect()

    def connect(self) -> bool:
        """Connect to the arm and/or hand based on config."""
        self._state.set_state(PipelineState.IDLE, "Connecting devices")
        try:
            if self.config.run_arm:
                self._connect_robot()
            if self.config.run_hand:
                self._connect_hand_and_grasper()
            self._state.set_state(PipelineState.READY, "Devices connected")
            return True
        except Exception as exc:
            self._state.set_state(
                PipelineState.ERROR,
                f"Connection failed: {exc}",
                error=str(exc),
            )
            self._safe_disconnect()
            return False

    def disconnect(self) -> None:
        """Return arm to origin and disconnect all devices."""
        try:
            if self.config.run_arm and self._rob is not None:
                try:
                    self._rob.movej(
                        list(self.config.arm_origin_pose),
                        acc=self.config.arm_acc,
                        vel=self.config.arm_vel,
                        wait=False,
                    )
                    wait_arm_move_completed(self._rob, self.config.arm_origin_pose)
                except Exception as exc:
                    _logger.warning("Failed to return arm to origin: %s", exc)
        finally:
            self._safe_disconnect()
            self._state.set_state(
                PipelineState.STOPPED,
                "Devices disconnected",
            )

    def _safe_disconnect(self) -> None:
        if self._hand is not None:
            try:
                self._hand.tactile_close()
            except Exception:
                _logger.exception("Failed to close tactile sensors")
            try:
                self._hand.close()
            except Exception:
                _logger.exception("Failed to close hand")
            self._hand = None
        if self._rob is not None:
            try:
                self._rob.close()
            except Exception:
                _logger.exception("Failed to close robot connection")
            self._rob = None
        self._grasper = None

    def _connect_robot(self) -> None:
        last_exc: Exception | None = None
        max_attempts = 5
        retry_delay_s = 1.0
        use_rt = False
        for attempt in range(1, max_attempts + 1):
            try:
                self._rob = urx.Robot(self.config.robot_ip, use_rt=use_rt)
                break
            except Exception as exc:
                last_exc = exc
                if attempt < max_attempts:
                    time.sleep(retry_delay_s)

        if self._rob is None:
            raise RuntimeError(
                f"Failed to connect robot after {max_attempts} attempts: {last_exc}"
            )

        time.sleep(1)
        self._rob.movej(
            list(self.config.arm_origin_pose),
            acc=self.config.arm_acc,
            vel=self.config.arm_vel,
            wait=False,
        )
        wait_arm_move_completed(self._rob, self.config.arm_origin_pose)
        time.sleep(1)

    def _connect_hand_and_grasper(self) -> None:
        self._hand = GHand(product_type=ProductType.G5, comm_type=CommType.ETHERCAT)
        if not self._open_dexterous_hand(self._hand):
            raise RuntimeError("Hand connection failed")
        if not self._hand.tactile_open():
            raise RuntimeError("Failed to open tactile sensors")
        self._move_hand_open_if_supported(self._hand)
        time.sleep(2)

        runtime_config = build_demo_runtime_config(
            grasp_object=self.config.grasp_object,
            hold_time_s=self.config.grasp_hold_time_s,
        )
        self._grasper = AdaptiveGrasper(
            hand=self._hand,
            config=runtime_config.adaptive_config,
        )

    def _open_dexterous_hand(self, hand: GHand) -> bool:
        iface = self.config.hand_interface
        try:
            return bool(hand.open(iface))
        except TypeError:
            _logger.debug("hand.open('%s') failed, trying legacy signature", iface)
            return bool(hand.open(CommType.ETHERCAT, iface))
        # Legacy auto-scan (slow — tries every network interface):
        # try:
        #     return bool(hand.open("auto"))
        # except TypeError:
        #     return bool(hand.open(CommType.ETHERCAT, "auto"))

    def _move_hand_open_if_supported(self, hand: GHand) -> None:
        move_joints = getattr(hand, "move_joints", None)
        if move_joints is None:
            return
        hand_open_joints = [
            JointCommand(id=joint_id, angle=angle, speed=100, torque=80)
            for joint_id, angle in HAND_OPEN_JOINT_SPECS
        ]
        move_joints(hand_open_joints)

    def _prepare_poses(
        self,
        target_pose: Sequence[float],
    ) -> tuple[list[float], list[float]]:
        """Normalize target pose and compute the lifted pose."""
        target = [float(value) for value in target_pose]
        lifted = lifted_pose_in_robot_base(
            target,
            self.config.lift_distance_m,
        )
        self._state.set_target_poses(target, lifted)
        return target, lifted

    def plan(self, target_pose: Sequence[float]) -> dict[str, Any]:
        """Solve the IK plan for grasp/lift/place without moving hardware."""
        self._state.set_state(PipelineState.PLANNING, "Solving IK plan")
        target_pose, lifted_pose = self._prepare_poses(target_pose)

        current_joints = list(self.config.arm_origin_pose)

        planned: dict[str, Any] = {}
        for label, pose in (
            ("grasp", target_pose),
            ("lift", lifted_pose),
            ("place", target_pose),
        ):
            joints = solve_pose_joints_from_current(
                self.config.tcp_pose_in_ee_link,
                current_joints,
                pose,
            )
            if joints is None:
                error = f"No IK solution for {label}"
                self._state.set_state(PipelineState.ERROR, error, error=error)
                return {}
            planned[label] = joints
            current_joints = list(joints)

        self._state.set_state(PipelineState.COMPLETED, "IK plan completed")
        return planned

    def set_grasp_object(self, grasp_object: str) -> None:
        """Switch grasp object profile between picks (e.g. Tube→plastic_cylinder, box→plastic_box)."""
        runtime_config = build_demo_runtime_config(
            grasp_object=grasp_object,
            hold_time_s=self.config.grasp_hold_time_s,
        )
        new_config = runtime_config.adaptive_config
        self._grasper.config = new_config
        self._grasper._components = build_adaptive_grasp_components(
            hand=self._hand,
            config=new_config,
            get_monotonic_time=self._grasper._get_monotonic_time,
        )
        self._grasper._sensor = self._grasper._components.sensor
        self._grasper._tactile = self._grasper._components.tactile
        self._grasper._safety = self._grasper._components.safety
        self._grasper._joint_builder = self._grasper._components.joint_builder
        self._grasper._hold_planner_factory = self._grasper._components.hold_planner_factory
        self._grasper._visualizer = self._grasper._components.visualizer
        self._grasper._torque_joints = self._grasper._joint_builder.torque_joints
        _logger.info("Switched grasp object → %s", grasp_object)

    def grasp(self, target_pose: Sequence[float]) -> bool:
        """Execute one full vision-guided grasp sequence."""
        self._state.set_state(PipelineState.TARGET_RECEIVED, "Target pose received")
        target_pose, lifted_pose = self._prepare_poses(target_pose)

        try:
            self._state.set_state(PipelineState.PLANNING, "Planning grasp sequence")

            if self.config.run_arm:
                if not self._run_arm_move_step(
                    target_pose,
                    "grasp",
                    PipelineState.MOVING_TO_GRASP,
                    "Moving to visual target TCP pose",
                    "Moving to visual target TCP pose failed",
                ):
                    return False

            if self.config.run_hand:
                self._state.set_state(PipelineState.GRASPING, "Starting adaptive grasp")
                if not self._grasper.grasp_core():
                    self._state.set_state(
                        PipelineState.ERROR,
                        f"Adaptive grasp failed at {self._grasper.get_state().value}",
                    )
                    return False
                self._state.set_state(PipelineState.GRASP_HOLD, "Adaptive grasp hold active")
                time.sleep(2.0)
                # self._grasper.wait_for_completion(poll_period_s=0.1)


            if self.config.run_arm:
                if not self._run_arm_move_step(
                    lifted_pose,
                    "lift",
                    PipelineState.LIFTING,
                    "Lifting object along robot base +Z",
                    "Lifting object failed",
                ):
                    self._release_if_needed()
                    return False

                self._state.set_state(
                    PipelineState.LIFT_HOLD,
                    f"Holding lifted object for {self.config.place_hold_s:.1f}s",
                )
                time.sleep(self.config.place_hold_s)

                if not self._run_arm_move_step(
                    target_pose,
                    "place",
                    PipelineState.PLACING,
                    "Returning to original target TCP pose",
                    "Returning to original target TCP pose failed",
                ):
                    self._release_if_needed()
                    return False

            self._release_if_needed()
            self._state.set_state(
                PipelineState.COMPLETED,
                "Vision-guided sequence done",
            )
            return True

        except (CommunicationError, HandStateError) as exc:
            self._state.set_state(
                PipelineState.ERROR,
                f"{type(exc).__name__}: {exc}",
                error=str(exc),
            )
            self._release_if_needed()
            raise
        except Exception as exc:
            self._state.set_state(
                PipelineState.ERROR,
                f"{type(exc).__name__}: {exc}",
                error=str(exc),
            )
            self._release_if_needed()
            return False

    def pick_and_place(
        self,
        pick_pose: Sequence[float],
        place_pose: Sequence[float],
    ) -> bool:
        """Pick from *pick_pose*, place at *place_pose*.

        Sequence: approach above pick → descend to pick → grasp → lift →
        move above place → descend to place → release → lift away.
        """
        pick_target = [float(v) for v in pick_pose]
        place_target = [float(v) for v in place_pose]

        pick_lifted = lifted_pose_in_robot_base(
            pick_target, self.config.lift_distance_m,
        )
        place_lifted = lifted_pose_in_robot_base(
            place_target, self.config.lift_distance_m,
        )

        # Intermediate waypoint heights
        approach_dist = self.config.approach_distance_m
        if approach_dist > 0:
            pick_approach = lifted_pose_in_robot_base(pick_target, approach_dist)
            place_approach = lifted_pose_in_robot_base(place_target, approach_dist)
        else:
            pick_approach = None
            place_approach = None

        self._state.set_target_poses(pick_target, pick_lifted)
        self._state.set_state(
            PipelineState.TARGET_RECEIVED,
            "Pick-and-place: pick pose received",
        )

        try:
            # --- approach above pick (optional) ---
            if pick_approach is not None and self.config.run_arm:
                if not self._run_arm_move_step(
                    pick_approach,
                    "approach",
                    PipelineState.MOVING_TO_GRASP,
                    "Approaching pick from above",
                    "Approach to pick failed",
                ):
                    return False

            # --- move to pick pose ---
            if self.config.run_arm:
                if not self._run_arm_move_step(
                    pick_target,
                    "pick",
                    PipelineState.MOVING_TO_GRASP,
                    "Moving to pick TCP pose",
                    "Moving to pick TCP pose failed",
                ):
                    return False

            # --- adaptive grasp ---
            if self.config.run_hand:
                self._state.set_state(
                    PipelineState.GRASPING, "Starting adaptive grasp",
                )
                if not self._grasper.grasp_core():
                    self._state.set_state(
                        PipelineState.ERROR,
                        f"Adaptive grasp failed at {self._grasper.get_state().value}",
                    )
                    return False
                self._state.set_state(
                    PipelineState.GRASP_HOLD, "Adaptive grasp hold active",
                )
                time.sleep(2.0)

            # --- lift from pick ---
            if self.config.run_arm:
                if not self._run_arm_move_step(
                    pick_lifted,
                    "lift",
                    PipelineState.LIFTING,
                    "Lifting object from pick position",
                    "Lifting object failed",
                ):
                    self._release_if_needed()
                    return False

                self._state.set_state(
                    PipelineState.LIFT_HOLD,
                    f"Object lifted, holding {self.config.place_hold_s:.1f}s before move",
                )
                time.sleep(self.config.place_hold_s)

            # --- move above place position ---
            if self.config.run_arm:
                _place_above = place_approach if place_approach is not None else place_lifted
                if not self._run_arm_move_step(
                    _place_above,
                    "move_to_place",
                    PipelineState.MOVING_TO_PLACE,
                    "Moving above place position",
                    "Moving above place position failed",
                ):
                    self._release_if_needed()
                    return False

                # --- descend to place ---
                if not self._run_arm_move_step(
                    place_target,
                    "descend_to_place",
                    PipelineState.PLACING_OBJECT,
                    "Descending to place position",
                    "Descending to place position failed",
                ):
                    self._release_if_needed()
                    return False

            # --- release ---
            self._release_if_needed()

            # --- lift away from place ---
            if self.config.run_arm:
                self._state.set_state(
                    PipelineState.LIFT_AWAY, "Lifting away from place",
                )
                move_to_tcp_pose(
                    self._rob,
                    self.config.tcp_pose_in_ee_link,
                    place_lifted,
                    "lift_away",
                    arm_acc=self.config.arm_acc,
                    arm_vel=self.config.arm_vel,
                )

            self._state.set_state(
                PipelineState.COMPLETED,
                "Pick-and-place sequence done",
            )
            return True

        except (CommunicationError, HandStateError) as exc:
            self._state.set_state(
                PipelineState.ERROR,
                f"{type(exc).__name__}: {exc}",
                error=str(exc),
            )
            self._release_if_needed()
            raise
        except Exception as exc:
            self._state.set_state(
                PipelineState.ERROR,
                f"{type(exc).__name__}: {exc}",
                error=str(exc),
            )
            self._release_if_needed()
            return False

    def move_to_origin(self) -> bool:
        """Return the arm to the origin joint pose, same as disconnect does."""
        if not self.config.run_arm or self._rob is None:
            return True
        origin = list(self.config.arm_origin_pose)
        self._state.set_state(PipelineState.MOVING_TO_ORIGIN, "Returning to origin")
        try:
            self._rob.movej(origin, acc=self.config.arm_acc, vel=self.config.arm_vel, wait=False)
            ok = wait_arm_move_completed(self._rob, origin)
            if not ok:
                self._state.set_state(PipelineState.ERROR, "Return to origin timed out")
                return False
            self._state.set_state(PipelineState.READY, "At origin, ready for next task")
            return True
        except Exception as exc:
            self._state.set_state(PipelineState.ERROR, f"Return to origin failed: {exc}", error=str(exc))
            return False

    def _run_arm_move_step(
        self,
        pose: Sequence[float],
        label: str,
        state: PipelineState,
        message: str,
        failure_message: str,
    ) -> bool:
        self._state.set_state(state, message)
        try:
            move_to_tcp_pose(
                self._rob,
                self.config.tcp_pose_in_ee_link,
                pose,
                label,
                arm_acc=self.config.arm_acc,
                arm_vel=self.config.arm_vel,
            )
            return True
        except Exception as exc:
            self._state.set_state(PipelineState.ERROR, failure_message, error=str(exc))
            return False

    def _release_if_needed(self) -> None:
        if self.config.run_hand and self._grasper is not None:
            try:
                if self._state.state != PipelineState.ERROR:
                    self._state.set_state(PipelineState.RELEASING, "Releasing object")
                self._grasper.release()
                self._move_hand_open_if_supported(self._hand)
            except Exception as exc:
                _logger.warning("Failed to release hand: %s", exc)
