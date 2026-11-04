"""Protocol failures and bounded child-process cleanup, without hardware."""
import json
from pathlib import Path
import queue
import subprocess
import sys
import threading
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'examples/basic'))
from lite1_cpp import CppHand


class ClientFailureTests(unittest.TestCase):
    def client(self):
        hand = CppHand.__new__(CppHand)
        hand._lock = threading.RLock()
        hand._messages = queue.Queue()
        hand._broken = False
        hand._reader = Mock()
        hand.process = Mock()
        hand.process.poll.return_value = None
        hand.process.stdin.closed = False
        return hand

    def test_timeout_prevents_later_motion_requests(self):
        hand = self.client()
        with self.assertRaises(TimeoutError):
            hand._receive(0.001)
        with self.assertRaisesRegex(RuntimeError, '失去通信'):
            hand.request('grasp')
        hand.process.stdin.write.assert_not_called()

    def test_malformed_response_breaks_protocol(self):
        hand = self.client()
        hand._messages.put('SDK debug output\n')
        with self.assertRaisesRegex(RuntimeError, '格式错误'):
            hand._receive(0.1)
        self.assertTrue(hand._broken)

    def test_unresponsive_bridge_is_terminated_then_killed_before_close_returns(self):
        hand = self.client()
        hand._broken = True
        hand.process.wait.side_effect = [subprocess.TimeoutExpired('bridge', 3),
                                        subprocess.TimeoutExpired('bridge', 1), 0]
        hand.close()
        hand.process.stdin.close.assert_called()
        hand.process.terminate.assert_called_once()
        hand.process.kill.assert_called_once()
        self.assertEqual(hand.process.wait.call_count, 3)


if __name__ == '__main__':
    unittest.main()
