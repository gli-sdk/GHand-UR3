"""Offline checks for the physical motion sequence; no hardware connections."""
import importlib.util
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "examples/basic/lite1_pick_place.py"
sys.path.insert(0, str(SCRIPT.parent))


class Robot:
    def __init__(self, pose):
        self.pose = list(pose)
        self.events = []
        self.stuck = False

    def movel(self, pose, **kwargs):
        self.events.append(tuple(pose))
        if not self.stuck:
            self.pose = list(pose)

    def getl(self, wait=False):
        return self.pose

    def is_running(self):
        return True

    def is_program_running(self):
        return False


class PickPlaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        assert SCRIPT.exists(), "The Lite1 pick/place example has not been implemented"
        spec = importlib.util.spec_from_file_location("lite1_pick_place", SCRIPT)
        cls.app = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.app)

    def setUp(self):
        self.cfg = json.loads((ROOT / "config/lite1_pick_place.json").read_text())
        self.cfg["a_pose"] = [0.1, -0.3, 0.2, 0.0, 3.14, 0.0]
        self.cfg.pop("tcp_offset", None)
        self.cfg["grasp_currents_pct"] = {k: 0 for k in self.cfg["grasp_currents_pct"]}
        self.cfg["move_timeout_s"] = 0.01

    def test_single_point_waypoint_changes_only_base_z(self):
        self.cfg.pop("x_offset_m", None)
        self.app.validate_config(self.cfg)
        original = list(self.cfg["a_pose"])
        a, above_a = self.app.build_poses(self.cfg)
        self.assertEqual(a, original)
        self.assertEqual(above_a[:2], a[:2])
        self.assertEqual(above_a[3:], a[3:])
        self.assertAlmostEqual(above_a[2] - a[2], self.cfg["clearance_m"])
        self.assertEqual(self.cfg["a_pose"], original)

    def test_two_cycles_transfer_only_above_the_table(self):
        a, aa = self.app.build_poses(self.cfg)
        robot = Robot(a)
        def hand(action):
            robot.events.append(action)
        self.app.run_cycle(robot, hand, self.cfg)
        self.app.run_cycle(robot, hand, self.cfg)
        expected = [tuple(aa), "open", tuple(a), "grasp", tuple(aa),
                    tuple(a), "open", tuple(aa)]
        self.assertEqual(robot.events, expected * 2)

    def test_grasp_failure_prevents_lift_and_transfer(self):
        a, aa = self.app.build_poses(self.cfg)
        robot = Robot(a)
        def hand(action):
            if action == "grasp":
                raise RuntimeError("hand fault")
        with self.assertRaisesRegex(RuntimeError, "hand fault"):
            self.app.run_cycle(robot, hand, self.cfg)
        self.assertEqual(robot.events, [tuple(aa), tuple(a)])

    def test_release_failure_prevents_final_lift(self):
        a, aa = self.app.build_poses(self.cfg)
        robot = Robot(a)
        opens = 0
        def hand(action):
            nonlocal opens
            robot.events.append(action)
            if action == "open":
                opens += 1
                if opens == 2:
                    raise RuntimeError("release failed")
        with self.assertRaisesRegex(RuntimeError, "release failed"):
            self.app.run_cycle(robot, hand, self.cfg)
        self.assertEqual(robot.events, [tuple(aa), "open", tuple(a), "grasp", tuple(aa),
                                       tuple(a), "open"])
        self.assertEqual(robot.pose, a)

    def test_hand_drift_error_identifies_motion_stage(self):
        a, _ = self.app.build_poses(self.cfg)
        robot = Robot(a)
        checks = 0
        def check():
            nonlocal checks
            checks += 1
            if checks == 3:
                raise RuntimeError("THUMB_TMC_AA 保持偏移")
        with self.assertRaisesRegex(RuntimeError,"THUMB_TMC_AA") as error:
            self.app.run_cycle(robot, Mock(), self.cfg, check)
        self.assertEqual(getattr(error.exception,'lite1_stage',None),"下降到 A 抓取位置")

    def test_open_hand_needs_no_taught_pose_or_grasp_currents_and_never_connects_arm(self):
        cfg = dict(self.cfg, a_pose=None, taught_open_angles_deg=None)
        hand = Mock()
        arm = SimpleNamespace(URRobot=Mock())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(cfg))
            before = path.read_text()
            with patch.dict(sys.modules, {"lite1_ur": arm}), \
                    patch.object(self.app, "CppHand", return_value=hand), contextlib.redirect_stdout(io.StringIO()):
                self.app.main(["--config", str(path), "--open-hand"])
            self.assertEqual(path.read_text(), before)
        arm.URRobot.assert_not_called()
        hand.move.assert_called_once_with("open")
        hand.stop.assert_called_once()
        hand.close.assert_called_once()

    def test_open_hand_failure_still_cleans_up(self):
        hand = Mock()
        hand.move.side_effect = RuntimeError("open failed")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(self.cfg))
            with patch.object(self.app, "CppHand", return_value=hand), \
                    self.assertRaisesRegex(RuntimeError, "open failed"):
                self.app.main(["--config", str(path), "--open-hand"])
        hand.stop.assert_called_once()
        hand.close.assert_called_once()

    def test_arm_timeout_prevents_hand_commands(self):
        robot = Robot(self.cfg["a_pose"])
        robot.stuck = True
        actions = []
        with self.assertRaises(TimeoutError):
            self.app.run_cycle(robot, actions.append, self.cfg)
        self.assertEqual(actions, [])

    def test_invalid_motion_and_hand_parameters_are_rejected(self):
        for key, value in (("a_pose", None), ("clearance_m", -0.1),
                           ("arm_velocity", 0),
                           ("hand_current", 0), ("hand_velocity", 101)):
            with self.subTest(key=key):
                cfg = dict(self.cfg, **{key: value})
                with self.assertRaises(ValueError):
                    self.app.validate_config(cfg)
        self.cfg["open_angles_deg"]["FF_MCP"] = 101
        with self.assertRaises(ValueError):
            self.app.validate_config(self.cfg)

    def test_equivalent_rotation_vectors_are_same_orientation(self):
        self.assertTrue(self.app.pose_near([0, 0, 0, 0, 0, 3.141592653589793],
                                           [0, 0, 0, 0, 0, -3.141592653589793]))

    def test_teach_prepares_hand_before_recording_and_never_moves_arm(self):
        axes = ("X", "Y", "Z", "Rx", "Ry", "Rz")
        data = dict(zip(axes, self.cfg["a_pose"]))
        robot = Mock()
        robot.secmon.get_cartesian_info.return_value = data
        robot.getl.return_value = list(self.cfg["a_pose"])
        connection = Mock()
        connection.__enter__ = Mock(return_value=robot)
        connection.__exit__ = Mock(return_value=False)
        urx = SimpleNamespace(URRobot=Mock(return_value=connection))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            cfg = dict(self.cfg, a_pose=None, tcp_offset=None)
            path.write_text(json.dumps(cfg))
            events = []
            hand = Mock()
            hand.move.side_effect = lambda action: events.append(action)
            def confirm():
                self.assertEqual(events, ["open"])
                urx.URRobot.assert_not_called()
            with patch.dict(sys.modules, {"lite1_ur": urx}), contextlib.redirect_stdout(io.StringIO()), \
                    patch.object(self.app, "CppHand", return_value=hand), patch("builtins.input", side_effect=confirm):
                self.app.main(["--config", str(path), "--teach"])
            hand.stop.assert_called_once()
            hand.close.assert_called_once()
            saved = json.loads(path.read_text())
        self.assertEqual(saved["a_pose"], self.cfg["a_pose"])
        self.assertNotIn("tcp_offset", saved)
        self.assertEqual(saved["taught_open_angles_deg"], self.cfg["open_angles_deg"])
        self.assertEqual(robot.mock_calls, [unittest.mock.call.getl(wait=True)])

    def test_pose_only_config_supports_preview(self):
        self.app.validate_config(self.cfg)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(self.cfg))
            with patch.object(self.app, "CppHand") as hand, contextlib.redirect_stdout(io.StringIO()):
                self.app.main(["--config", str(path)])
            hand.assert_not_called()

    def test_execute_uses_current_pose_without_tcp_offset_feedback(self):
        self.cfg["grasp_currents_pct"] = {k: 5 for k in self.cfg["grasp_currents_pct"]}
        self.cfg["taught_open_angles_deg"] = dict(self.cfg["open_angles_deg"])
        robot = Mock()
        robot.getl.return_value = list(self.cfg["a_pose"])
        robot.is_running.return_value = True
        robot.is_program_running.return_value = False
        axes = ("X", "Y", "Z", "Rx", "Ry", "Rz")
        robot.secmon.get_cartesian_info.return_value = dict(zip(axes, self.cfg["a_pose"]))
        urx = SimpleNamespace(URRobot=Mock(return_value=robot))
        hand = Mock()
        with patch.dict(sys.modules, {"lite1_ur": urx}), patch.object(self.app, "CppHand", return_value=hand), \
                patch.object(self.app, "run_cycle") as cycle, contextlib.redirect_stdout(io.StringIO()):
            self.app.execute(self.cfg, 1)
        robot.getl.assert_called_once_with(wait=True)
        robot.secmon.get_cartesian_info.assert_not_called()
        cycle.assert_called_once_with(robot, hand.move, self.cfg, hand.status)

    def test_execution_returns_to_a_before_first_cycle(self):
        self.cfg["grasp_currents_pct"] = {k: 5 for k in self.cfg["grasp_currents_pct"]}
        self.cfg["taught_open_angles_deg"] = dict(self.cfg["open_angles_deg"])
        a, aa = self.app.build_poses(self.cfg)
        current = list(a)
        current[0] += .025
        current[2] += .03
        current[3] += .1
        robot = Robot(current)
        robot.stopl, robot.close = Mock(), Mock()
        module = SimpleNamespace(URRobot=Mock(return_value=robot))
        hand = Mock()
        hand.move.side_effect = lambda action: robot.events.append(action)
        def cycle(*args):
            self.assertEqual(robot.pose, a)
            robot.events.append("cycle")
        with patch.dict(sys.modules, {"lite1_ur": module}), \
                patch.object(self.app, "CppHand", return_value=hand), \
                patch.object(self.app, "run_cycle", side_effect=cycle), contextlib.redirect_stdout(io.StringIO()):
            self.app.execute(self.cfg, 1)
        raised = list(current)
        raised[2] = aa[2]
        self.assertEqual(robot.events, ["open", tuple(raised), tuple(aa), tuple(a), "cycle"])
        hand.stop.assert_called_once()
        robot.stopl.assert_called_once()

    def test_startup_above_waypoint_aligns_before_descending_and_is_slow(self):
        a, aa = self.app.build_poses(self.cfg)
        current = list(aa)
        current[0] += .025
        current[2] += .05
        robot = Robot(current)
        aligned = list(aa)
        aligned[2] = current[2]
        with patch.object(robot, "movel", wraps=robot.movel) as move:
            self.app.prepare_start(robot, Mock(), self.cfg)
        self.assertEqual(robot.events, [tuple(aligned), tuple(a)])
        for call in move.call_args_list:
            self.assertLessEqual(call.kwargs["vel"], .03)
            self.assertLessEqual(call.kwargs["acc"], .1)

    def test_startup_already_at_a_does_not_move_arm(self):
        robot = Robot(self.cfg["a_pose"])
        hand = Mock()
        self.app.prepare_start(robot, hand, self.cfg)
        self.assertEqual(robot.events, [])
        hand.move.assert_called_once_with("open")

    def test_startup_protection_or_active_program_prevents_motion(self):
        for ready, running in ((False, False), (True, True)):
            robot = Robot(self.cfg["a_pose"])
            robot.is_running = Mock(return_value=ready)
            robot.is_program_running = Mock(return_value=running)
            hand = Mock()
            with self.subTest(ready=ready, running=running), self.assertRaises(RuntimeError):
                self.app.prepare_start(robot, hand, self.cfg)
            self.assertEqual(robot.events, [])
            hand.move.assert_not_called()

    def test_startup_rejects_far_or_below_work_area_before_opening(self):
        a, aa = self.app.build_poses(self.cfg)
        for current in ([aa[0]+1, *aa[1:]], [a[0], a[1], a[2]-.05, *a[3:]]):
            robot, hand = Robot(current), Mock()
            with self.assertRaisesRegex(RuntimeError, "自动回位范围"):
                self.app.prepare_start(robot, hand, self.cfg)
            self.assertEqual(robot.events, [])
            hand.move.assert_not_called()

    def test_startup_hand_failure_prevents_arm_motion_and_has_stage(self):
        a, aa = self.app.build_poses(self.cfg)
        robot, hand = Robot(aa), Mock()
        hand.move.side_effect = RuntimeError("hand fault")
        with self.assertRaisesRegex(RuntimeError, "hand fault") as error:
            self.app.prepare_start(robot, hand, self.cfg)
        self.assertEqual(robot.events, [])
        self.assertEqual(error.exception.lite1_stage, "启动回位：预抓张手")

    def test_startup_motion_timeout_prevents_cycle_and_cleans_up(self):
        self.cfg["grasp_currents_pct"] = {k: 5 for k in self.cfg["grasp_currents_pct"]}
        self.cfg["taught_open_angles_deg"] = dict(self.cfg["open_angles_deg"])
        a, aa = self.app.build_poses(self.cfg)
        current = list(a)
        current[0] += .025
        robot = Robot(current)
        robot.stuck = True
        robot.stopl, robot.close = Mock(), Mock()
        hand = Mock()
        module = SimpleNamespace(URRobot=Mock(return_value=robot))
        with patch.dict(sys.modules, {"lite1_ur": module}), \
                patch.object(self.app, "CppHand", return_value=hand), \
                patch.object(self.app, "run_cycle") as cycle, self.assertRaises(TimeoutError) as error:
            self.app.execute(self.cfg, 1)
        self.assertEqual(error.exception.lite1_stage, "启动回位：原地抬高")
        self.assertEqual(len(robot.events), 1)
        cycle.assert_not_called()
        robot.stopl.assert_called_once()
        hand.stop.assert_called_once()

    def test_protected_arm_never_receives_movel(self):
        robot = Robot(self.cfg["a_pose"])
        robot.is_running = Mock(return_value=False)
        with self.assertRaises(RuntimeError):
            self.app.move_arm(robot, self.cfg["a_pose"], self.cfg)
        self.assertEqual(robot.events, [])

    def test_hand_log_existing_file_blocks_execution_before_device_connection(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "config.json"
            config.write_text(json.dumps(self.cfg))
            log = Path(directory) / "hand.jsonl"
            log.write_text("existing data")
            with patch.object(self.app, "CppHand") as hand, \
                    contextlib.redirect_stdout(io.StringIO()), self.assertRaises(FileExistsError):
                self.app.main(["--config", str(config), "--execute", "--hand-log", str(log)])
            hand.assert_not_called()
            self.assertEqual(log.read_text(), "existing data")

    def test_cleanup_disconnects_both_devices_even_if_stop_fails(self):
        robot, device = Mock(), Mock()
        robot.stopl.side_effect = RuntimeError("link lost")
        device.stop.return_value = False
        with contextlib.redirect_stderr(io.StringIO()):
            self.app.cleanup(robot, device)
        robot.stopl.assert_called_once()
        device.stop.assert_called_once()
        robot.close.assert_called_once()
        device.close.assert_called_once()
        device.move_joints.assert_not_called()

    def test_stalled_arm_stop_does_not_block_hand_or_disconnect(self):
        release = threading.Event()
        robot, device = Mock(), Mock()
        robot.stopl.side_effect = lambda: release.wait(2)
        try:
            with contextlib.redirect_stderr(io.StringIO()):
                self.app.cleanup(robot, device, timeout=0.01)
            device.stop.assert_called_once()
            device.close.assert_called_once()
            robot.close.assert_called_once()
            self.assertFalse(release.is_set())
        finally:
            release.set()

    def test_cleanup_waits_for_hand_shutdown_beyond_arm_join_timeout(self):
        completed = threading.Event()
        hand = Mock()
        def close():
            completed.wait(0.03)
            completed.set()
        hand.close.side_effect = close
        self.app.cleanup(None, hand, timeout=0.001)
        self.assertTrue(completed.is_set())

    def test_unconfigured_current_blocks_execution_before_connections(self):
        with patch.object(self.app, "CppHand") as hand:
            with self.assertRaisesRegex(ValueError, "闭合电流尚未配置"):
                self.app.execute(self.cfg, 1)
            hand.assert_not_called()

    def test_changed_pregrasp_pose_requires_new_teaching(self):
        self.cfg["grasp_currents_pct"] = {k: 5 for k in self.cfg["grasp_currents_pct"]}
        self.cfg["taught_open_angles_deg"] = dict(self.cfg["open_angles_deg"])
        self.cfg["open_angles_deg"]["THUMB_TMC_AA"] += 5
        with patch.object(self.app, "CppHand") as hand:
            with self.assertRaisesRegex(ValueError, "重新 --teach"):
                self.app.execute(self.cfg, 1)
            hand.assert_not_called()

    def test_hand_fault_during_arm_movement_aborts_cycle(self):
        robot = Robot(self.cfg["a_pose"])
        actions = []
        with self.assertRaisesRegex(RuntimeError, "lost feedback"):
            self.app.run_cycle(robot, actions.append, self.cfg,
                Mock(side_effect=RuntimeError("lost feedback")))
        self.assertEqual(robot.events, [])
        self.assertEqual(actions, [])

    def test_arm_status_reads_pose_without_connecting_hand_or_sending_motion(self):
        robot = Mock()
        robot.getl.return_value = self.cfg["a_pose"]
        robot.is_running.return_value = True
        robot.is_program_running.return_value = False
        connection = Mock()
        connection.__enter__ = Mock(return_value=robot)
        connection.__exit__ = Mock(return_value=False)
        module = SimpleNamespace(URRobot=Mock(return_value=connection))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(self.cfg))
            with patch.dict(sys.modules, {"lite1_ur": module}), patch.object(self.app, "CppHand") as hand, \
                    contextlib.redirect_stdout(io.StringIO()):
                self.app.main(["--config", str(path), "--arm-status"])
        hand.assert_not_called()
        robot.getl.assert_called_once_with(wait=True)
        robot.movel.assert_not_called()
        robot.stopl.assert_not_called()

    def test_status_does_not_send_hand_or_arm_motion(self):
        hand = Mock(identity={"sdk_version": "3.1.0"})
        hand.status.return_value = {"fault": False}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(self.cfg))
            with patch.object(self.app, "CppHand", return_value=hand), contextlib.redirect_stdout(io.StringIO()):
                self.app.main(["--config", str(path), "--status"])
        hand.move.assert_not_called()
        hand.stop.assert_not_called()
        hand.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
