"""UR secondary interface regression tests using a local simulated controller."""
import socket
import struct
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'examples/basic'))
from lite1_ur import SecondaryParser, SecondaryMonitor, URRobot


def packet(kind, payload):
    return struct.pack('!IB', len(payload) + 5, kind) + payload


def state_packet(emergency=False, protective=False):
    mode = struct.pack('!Q???????BBdddB', 12345, True, True, True,
                       emergency, protective, False, False, 7, 0, 1.0, 1.0, 1.0, 0)
    cart = struct.pack('!12d', .1, -.3, .2, 0, 3.14, 0, *([0]*6))
    return packet(16, packet(0, mode) + packet(4, cart))


class Controller:
    def __init__(self, delay=0):
        self.delay = delay
        self.stop = threading.Event()
        self.received = bytearray()
        self.received_event = threading.Event()
        self.pause_feedback = threading.Event()
        self.listener = socket.socket()
        self.listener.bind(('127.0.0.1', 0))
        self.listener.listen(1)
        self.port = self.listener.getsockname()[1]
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            with self.listener.accept()[0] as sock:
                sock.settimeout(.02)
                if self.stop.wait(self.delay):
                    return
                first = packet(20, b'\xff' * 19) + state_packet()
                sock.sendall(first[:7]); sock.sendall(first[7:])
                while not self.stop.wait(.02):
                    if not self.pause_feedback.is_set():
                        sock.sendall(state_packet())
                    try:
                        data = sock.recv(4096)
                        if not data:
                            return
                        self.received.extend(data)
                        self.received_event.set()
                    except TimeoutError:
                        pass
        except OSError:
            pass

    def close(self):
        self.stop.set()
        self.listener.close()
        self.thread.join(1)


class FeedbackTests(unittest.TestCase):
    def test_47_byte_mode_is_decoded_as_modern_robot_ready(self):
        parser = SecondaryParser()
        data = parser.parse(state_packet())
        self.assertGreaterEqual(parser.version, (3, 2))
        self.assertEqual(data['RobotModeData']['controlMode'], 0)
        self.assertEqual(data['RobotModeData']['speedScaling'], 1)
        self.assertEqual(data['RobotModeData']['robotMode'], 7)
        self.assertEqual(data['CartesianInfo']['Z'], .2)

    def test_unknown_mode_layout_is_rejected(self):
        with self.assertRaises(ValueError):
            SecondaryParser().parse(packet(16, packet(0, b'\0' * 35)))

    def test_startup_survives_delay_longer_than_old_half_second_timeout(self):
        server = Controller(delay=.65)
        monitor = None
        try:
            monitor = SecondaryMonitor('127.0.0.1', port=server.port, startup_timeout=2)
            self.assertTrue(monitor.running)
            self.assertEqual(monitor.get_cartesian_info(wait=True)['Z'], .2)
            self.assertFalse(monitor.is_program_running())
        finally:
            if monitor:
                monitor.close()
                self.assertFalse(monitor.is_alive())
            server.close()
        self.assertEqual(server.received, b'')

    def test_constructor_failure_closes_socket_and_thread(self):
        server = Controller(delay=.4)
        try:
            with self.assertRaisesRegex(TimeoutError, '反馈'):
                SecondaryMonitor('127.0.0.1', port=server.port, startup_timeout=.05)
        finally:
            server.close()

    def test_disconnect_is_reported_and_commands_are_not_retried(self):
        server = Controller()
        monitor = None
        try:
            monitor = SecondaryMonitor('127.0.0.1', port=server.port)
            server.stop.set()
            with self.assertRaises(ConnectionError):
                monitor.get_cartesian_info(wait=True)
            with self.assertRaises(ConnectionError):
                monitor.send_program('movel(p[0,0,0,0,0,0])')
        finally:
            if monitor:
                monitor.close()
            server.close()
        self.assertEqual(server.received, b'')

    def test_feedback_loss_blocks_motion_but_allows_one_bounded_stop(self):
        server = Controller()
        real_connection = socket.create_connection
        def connect(address, timeout):
            return real_connection(('127.0.0.1', server.port), timeout=timeout)
        try:
            with patch('lite1_ur.socket.create_connection', side_effect=connect):
                with URRobot('test-controller') as robot:
                    robot.secmon._feedback_timeout = .1
                    server.pause_feedback.set()
                    with self.assertRaises((TimeoutError, ConnectionError)):
                        for _ in range(20):
                            robot.getl(wait=True)
                    with self.assertRaises((TimeoutError, ConnectionError)):
                        robot.movel([.1,-.3,.2,0,3.14,0], wait=False)
                    robot.stopl()
                    self.assertTrue(server.received_event.wait(.5))
            self.assertEqual(server.received, b'stopl(0.5)\n')
        finally:
            server.close()

    def test_emergency_and_protective_stop_are_not_ready(self):
        for emergency, protective in ((True, False), (False, True)):
            mode = SecondaryParser().parse(state_packet(emergency, protective))['RobotModeData']
            self.assertFalse(SecondaryMonitor.mode_ready(mode))

    def test_urx_movel_format_is_preserved(self):
        server = Controller()
        real_connection = socket.create_connection
        def connect(address, timeout):
            return real_connection(('127.0.0.1', server.port), timeout=timeout)
        try:
            with patch('lite1_ur.socket.create_connection', side_effect=connect):
                with URRobot('test-controller', use_rt=False) as robot:
                    self.assertTrue(robot.is_running())
                    robot.movel([.1,-.3,.2,0,3.14,0], acc=.1, vel=.03, wait=False)
                    robot.getl(wait=True)
                    robot.getl(wait=True)
            self.assertIn(b'movel(p[', server.received)
            self.assertIn(b'v=0.03', server.received)
        finally:
            server.close()


if __name__ == '__main__':
    unittest.main()
