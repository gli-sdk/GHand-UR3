"""JSONL 手部反馈日志，仅保存现有请求收到的数据。正常记录最多 2 Hz，收到的故障立即记录；
断连时的 last_feedback 是历史快照，不是断连后的实测值。没有 AA 独立温度字段。

Optional JSONL capture of existing bridge replies; no device I/O.
"""
import copy
from datetime import datetime
import json
from pathlib import Path
import sys
import time

# SDK 3.1.0 include/ghand/types/errors.h (JointErrorCode).
JOINT_ERRORS = dict(enumerate((
    'NORMAL', 'MOTOR_HARDWARE_OVERCURRENT', 'MOTOR_CONTINUOUS_CURRENT_HIGH',
    'MOTOR_BUS_OVERCURRENT', 'MOTOR_HARDWARE_OVERVOLTAGE',
    'MOTOR_HARDWARE_UNDERVOLTAGE', 'MOTOR_PHASE_LOSS', 'MOTOR_STALLED',
    'MOTOR_CHIP_OVERTEMPERATURE', 'COMMUNICATION_LOST',
    'MOTOR_SOFTWARE_OVERVOLTAGE', 'MOTOR_SOFTWARE_UNDERVOLTAGE',
    'MOTOR_OVERTEMPERATURE', 'MOTOR_WINDING_OVERTEMPERATURE')))


class HandTelemetry:
    """At most 2 normal snapshots/s, every observed fault and protocol error.

    Open failures abort before device connection. Later disk errors warn once
    and disable logging, so a failed logger cannot suppress a stop request.
    This records replies when queried, not every EtherCAT frame or AA temperature.
    """
    def __init__(self, path):
        self.stream = None
        self.failed = False
        self.last_feedback = None
        self.last_feedback_at = None
        self.last_sample_at = float('-inf')
        if path is not None:
            path = Path(path)
            path.parent.mkdir(parents=True, exist_ok=True)
            self.stream = path.open('x', encoding='utf-8', buffering=1)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        if self.stream:
            try:
                self.stream.close()
            except OSError as error:
                print(f'手部日志关闭失败：{error}', file=sys.stderr)

    def event(self, event, **fields):
        if self.stream is None or self.failed:
            return
        try:
            self.stream.write(json.dumps(
                {'time': datetime.now().astimezone().isoformat(timespec='milliseconds'),
                 'event': event, **fields}, ensure_ascii=False, allow_nan=False) + '\n')
        except (OSError, ValueError, TypeError) as error:
            self.failed = True
            print(f'手部日志写入失败，已停止记录：{error}；设备停止流程仍保留。', file=sys.stderr)

    def status(self, feedback):
        if self.stream is None or self.failed:
            return
        now = time.monotonic()
        self.last_feedback = copy.deepcopy(feedback)
        self.last_feedback_at = now
        errors = {name: JOINT_ERRORS.get(j.get('error'), f"UNKNOWN_{j.get('error')}")
                  for name, j in feedback.get('joints', {}).items() if j.get('error')}
        if feedback.get('fault') or errors or now - self.last_sample_at >= .5:
            self.event('status', feedback=feedback, joint_errors=errors)
            self.last_sample_at = now

    def error(self, action, error):
        if self.stream is None or self.failed:
            return
        age = None if self.last_feedback_at is None else time.monotonic() - self.last_feedback_at
        self.event('error', action=action, error=str(error),
                   stage=getattr(error, 'lite1_stage', None),
                   last_feedback=self.last_feedback, last_feedback_age_s=age)
