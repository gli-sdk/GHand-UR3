"""Project-local UR3 secondary feedback compatibility; keep urx URScript generation.

Wire layout: https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/primary-secondary-guide.html
Only the state fields used by the Lite1 example are exposed. Importing is offline.
"""
import logging
import math
import socket
import struct
import threading
import time

from urx import URRobot as BaseURRobot


class SecondaryParser:
    def __init__(self):
        self.version = (0, 0)

    def parse(self, frame):
        if len(frame) < 5:
            raise ValueError('Incomplete UR packet header')
        size, kind = struct.unpack_from('!IB', frame)
        if size != len(frame) or kind != 16:
            raise ValueError('Expected one complete UR robot-state packet')
        result = {}
        offset = 5
        while offset < size:
            if offset + 5 > size:
                raise ValueError('Incomplete UR subpackage header')
            length, subtype = struct.unpack_from('!IB', frame, offset)
            if length < 5 or offset + length > size:
                raise ValueError('Invalid UR subpackage size')
            payload = frame[offset:offset + length]
            if subtype == 0:
                if length not in (38, 46, 47):
                    raise ValueError(f'Unsupported RobotModeData size: {length}')
                names = ('size', 'type', 'timestamp', 'isRobotConnected', 'isRealRobotEnabled',
                         'isPowerOnRobot', 'isEmergencyStopped', 'isSecurityStopped',
                         'isProgramRunning', 'isProgramPaused', 'robotMode', 'controlMode',
                         'speedFraction', 'speedScaling')
                fmt = '!IBQ???????BBdd'
                if length >= 46:
                    fmt += 'd'
                    names += ('speedFractionLimit',)
                if length == 47:
                    fmt += 'B'
                    names += ('reserved',)
                result['RobotModeData'] = dict(zip(names, struct.unpack(fmt, payload)))
                self.version = (3, 2) if length >= 46 else (3, 0)
            elif subtype == 4:
                if length not in (53, 101):
                    raise ValueError(f'Unsupported CartesianInfo size: {length}')
                values = struct.unpack_from('!6d', payload, 5)
                if not all(math.isfinite(v) for v in values):
                    raise ValueError('Non-finite UR Cartesian pose')
                result['CartesianInfo'] = dict(zip(('X', 'Y', 'Z', 'Rx', 'Ry', 'Rz'), values))
            # Other subpackages are skipped by their declared lengths.
            offset += length
        if not {'RobotModeData', 'CartesianInfo'} <= result.keys():
            raise ValueError('UR state packet missing mode or Cartesian pose')
        return result


class SecondaryMonitor(threading.Thread):
    def __init__(self, host, port=30002, startup_timeout=5.0, feedback_timeout=2.0):
        super().__init__(name='lite1-ur-feedback', daemon=True)
        self.host = host
        self._parser = SecondaryParser()
        self._condition = threading.Condition()
        self._send_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._dict = {}
        self._sequence = 0
        self._error = None
        self._closed = False
        self._last_state = 0.0
        self._feedback_timeout = feedback_timeout
        self._startup_deadline = time.monotonic() + startup_timeout
        self._socket = socket.create_connection((host, port), timeout=startup_timeout)
        self._socket.settimeout(.2)
        try:
            self.start()
            with self._condition:
                while not self._sequence:
                    self._check_locked()
                    remaining = self._startup_deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError(f'UR3 {host}:{port} 未在 {startup_timeout:g} 秒内返回有效反馈')
                    self._condition.wait(remaining)
                self._check_locked()
        except BaseException:
            self.close()
            raise

    @staticmethod
    def mode_ready(mode):
        return (mode['robotMode'] == 7 and mode['isRobotConnected']
                and mode['isRealRobotEnabled'] and mode['isPowerOnRobot']
                and not mode['isEmergencyStopped'] and not mode['isSecurityStopped'])

    def _check_locked(self):
        if self._error is not None:
            raise ConnectionError(f'UR3 {self.host}:30002 反馈连接失败：{self._error}') from self._error
        if self._stop_event.is_set():
            raise ConnectionError('UR3 feedback connection closed')
        if self._sequence and time.monotonic() - self._last_state > self._feedback_timeout:
            raise TimeoutError('UR3 状态反馈已超时，拒绝使用旧状态')

    def _fail(self, exc):
        with self._condition:
            if not self._stop_event.is_set():
                self._error = exc
            self._stop_event.set()
            self._condition.notify_all()

    def run(self):
        pending = bytearray()
        try:
            while not self._stop_event.is_set():
                deadline = (self._last_state + self._feedback_timeout
                            if self._sequence else self._startup_deadline)
                if time.monotonic() >= deadline:
                    raise TimeoutError('未收到有效 UR3 状态反馈')
                try:
                    chunk = self._socket.recv(8192)
                except socket.timeout:
                    continue  # A short recv timeout must not kill the reader.
                if not chunk:
                    raise ConnectionError('UR3 关闭了反馈连接')
                pending.extend(chunk)
                while len(pending) >= 5:
                    size, kind = struct.unpack_from('!IB', pending)
                    if size < 5 or size > 65536:
                        raise ValueError(f'Invalid UR packet size: {size}')
                    if len(pending) < size:
                        break
                    frame = bytes(pending[:size])
                    del pending[:size]
                    if kind != 16:
                        continue  # Version and other messages are complete framed packets.
                    data = self._parser.parse(frame)
                    with self._condition:
                        self._dict = data
                        self._last_state = time.monotonic()
                        self._sequence += 1
                        self._condition.notify_all()
        except Exception as exc:
            self._fail(exc)

    def wait(self, timeout=None):
        timeout = self._feedback_timeout if timeout is None else timeout
        deadline = time.monotonic() + timeout
        with self._condition:
            sequence = self._sequence
            while self._sequence == sequence:
                self._check_locked()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f'UR3 未在 {timeout:g} 秒内返回新的状态反馈')
                self._condition.wait(remaining)
            self._check_locked()

    def get_cartesian_info(self, wait=False):
        if wait:
            self.wait()
        with self._condition:
            self._check_locked()
            return dict(self._dict['CartesianInfo'])

    @property
    def running(self):
        with self._condition:
            self._check_locked()
            return self.mode_ready(self._dict['RobotModeData'])

    def is_program_running(self, wait=False):
        if wait:
            self.wait()
        with self._condition:
            self._check_locked()
            return self._dict['RobotModeData']['isProgramRunning']

    def send_program(self, program):
        self._send(program, require_feedback=True)

    def stop(self, acceleration):
        if not isinstance(acceleration, (int, float)) or not math.isfinite(acceleration) or acceleration <= 0:
            raise ValueError('Stop acceleration must be finite and positive')
        # Loss of incoming feedback must not suppress the best-effort stop.
        self._send(f'stopl({acceleration})', require_feedback=False)

    def _send(self, program, require_feedback):
        data = program.encode() if isinstance(program, str) else program
        with self._send_lock:
            with self._condition:
                if self._closed:
                    raise ConnectionError('UR3 command socket closed')
                if require_feedback:
                    self._check_locked()
            try:
                self._socket.sendall(data.rstrip(b'\n') + b'\n')
            except OSError as exc:
                self._fail(exc)
                raise ConnectionError('UR3 命令发送失败，未自动重发') from exc

    def close(self):
        self._stop_event.set()
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        try:
            self._socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self._socket.close()
        if self.ident is not None and threading.current_thread() is not self:
            self.join(timeout=1)


class URRobot(BaseURRobot):
    """Use urx's existing movel/stopl formatting with the local feedback monitor."""
    def __init__(self, host, use_rt=False):
        if use_rt:
            raise ValueError('Lite1 example uses only the UR secondary interface')
        self.logger = logging.getLogger('lite1.ur')
        self.host = host
        self.csys = None
        self.rtmon = None
        self.joinEpsilon = .01
        self.max_float_length = 6
        self.secmon = SecondaryMonitor(host)

    def stopl(self, acc=0.5):
        self.secmon.stop(acc)
