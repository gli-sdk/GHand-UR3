"""Hand telemetry uses the existing bridge responses, never a second connection."""
import copy
import importlib
import io
import json
from pathlib import Path
import queue
import sys
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch
import contextlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'examples/basic'))
from lite1_cpp import CppHand, JOINT_LIMITS

class TelemetryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        assert (ROOT/'examples/basic/lite1_telemetry.py').is_file(), '手部遥测记录尚未实现'
        cls.module = importlib.import_module('lite1_telemetry')

    def snapshot(self):
        return {'ok':True, 'fault':False, 'enabled':1,
                'joints':{n:dict(angle=75 if n=='THUMB_TMC_AA' else 0,
                                current=20, mode=0, state=2, error=0) for n in JOINT_LIMITS}}

    def client(self, telemetry):
        hand=CppHand.__new__(CppHand)
        hand.telemetry=telemetry
        hand._lock=threading.RLock()
        hand._messages=queue.Queue()
        hand._broken=False
        hand.process=Mock()
        hand.expected_modes=None
        hand.prepared_pose=None
        return hand

    def test_fault_is_written_before_status_raises_with_joint_error_name(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'hand.jsonl'
            with self.module.HandTelemetry(p) as log:
                hand=self.client(log)
                state=self.snapshot();state['fault']=True
                state['joints']['THUMB_TMC_AA']['error']=13
                hand._messages.put(json.dumps(state))
                with self.assertRaises(RuntimeError):hand.status()
            rows=[json.loads(x) for x in p.read_text().splitlines()]
            row=next(x for x in rows if x['event']=='status')
            self.assertEqual(row['feedback'],state)
            self.assertEqual(row['joint_errors']['THUMB_TMC_AA'],'MOTOR_WINDING_OVERTEMPERATURE')
            self.assertIn('time',row)
            self.assertEqual(len(hand.process.stdin.write.call_args_list),1)

    def test_disconnect_records_last_feedback_and_its_age(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'hand.jsonl'
            with self.module.HandTelemetry(p) as log:
                hand=self.client(log)
                state=self.snapshot()
                hand._messages.put(json.dumps(state));hand.status()
                hand._messages.put(json.dumps({'ok':False,'error':'Hand disconnected'}))
                with self.assertRaisesRegex(RuntimeError,'Hand disconnected'):hand.status()
            rows=[json.loads(x) for x in p.read_text().splitlines()]
            row=next(x for x in rows if x['event']=='error')
            self.assertEqual(row['last_feedback'],state)
            self.assertGreaterEqual(row['last_feedback_age_s'],0)
            self.assertEqual(row['action'],'status')

    def test_normal_samples_throttled_but_fault_within_window_recorded(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'hand.jsonl'
            with self.module.HandTelemetry(p) as log:
                state=self.snapshot();original=copy.deepcopy(state)
                with patch.object(self.module.time,'monotonic',side_effect=[1,1.1,1.2]):
                    log.status(state);log.status(state)
                    fault=copy.deepcopy(state);fault['joints']['THUMB_TMC_AA']['error']=8
                    log.status(fault)
                self.assertEqual(state,original)
            rows=[json.loads(x) for x in p.read_text().splitlines() if json.loads(x)['event']=='status']
            self.assertEqual(len(rows),2)
            self.assertEqual(rows[1]['joint_errors']['THUMB_TMC_AA'],'MOTOR_CHIP_OVERTEMPERATURE')

    def test_disk_failure_does_not_suppress_stop_request(self):
        with tempfile.TemporaryDirectory() as d:
            with self.module.HandTelemetry(Path(d)/'hand.jsonl') as log:
                broken=Mock();broken.write.side_effect=OSError('disk full')
                with patch.object(log,'stream',broken), contextlib.redirect_stderr(io.StringIO()) as errors:
                    hand=self.client(log);hand._messages.put(json.dumps({'ok':True}))
                    self.assertEqual(hand.request('stop'),{'ok':True})
                    self.assertIn('disk full',errors.getvalue())
                    hand.process.stdin.write.assert_called_once()

    def test_existing_log_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'hand.jsonl';p.write_text('keep')
            with self.assertRaises(FileExistsError):self.module.HandTelemetry(p)
            self.assertEqual(p.read_text(),'keep')

    def test_disabled_log_creates_no_file_and_handles_requests(self):
        with self.module.HandTelemetry(None) as log:
            hand=self.client(log);hand._messages.put(json.dumps(self.snapshot()))
            self.assertFalse(hand.status()['fault'])

if __name__=='__main__':unittest.main()
