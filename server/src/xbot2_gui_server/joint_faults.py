"""Forward joint fault state to XBot2 GUI clients.

Joint fault state is published by XBot2 (JointSafety) on the raw
``/diagnostics`` topic, as one ``DiagnosticStatus`` per joint named
``/xbot/joint/<joint>/fault``, following the fault contract of
xbot2_diagnostics (docs/fault_health_contract.md):

- ``fault_count`` and ``fault_report``: the currently active fault (if any)
- ``last_fault_report``, ``last_fault_level``, ``last_fault_detected_at``,
  ``last_fault_cleared_at``, ``last_fault_chatter_count``,
  ``occurrence_count``: the lifecycle of the last fault, held by XBot2

The handler keeps the latest state of every joint and sends it to clients
as ``joint_fault_state`` messages, only for the joints whose state changed.
New clients fetch the full state from ``GET /joint_faults``.
"""

import json
import math
import re
from typing import Any, Dict, Optional

from aiohttp import web
from diagnostic_msgs.msg import DiagnosticArray

from . import ros_utils
from .server import ServerBase

# ROS is initialized before extensions are imported by main.py.
ros_handle: ros_utils.RosWrapper = ros_utils.ros_handle

JOINT_FAULT_NAME = re.compile(r'^/?xbot/joint/(?P<joint>.+)/fault$')

# fields that identify a change worth forwarding (stamp and message excluded)
_STATE_KEYS = ('level', 'active', 'report', 'last_report', 'last_level',
               'detected_at', 'cleared_at', 'chatter_count', 'occurrence_count')


def _stamp_to_seconds(stamp) -> float:
    """Convert both ROS 1 and ROS 2 time messages to seconds."""
    if hasattr(stamp, 'sec'):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9
    if hasattr(stamp, 'to_sec'):
        return stamp.to_sec()
    return float(stamp.secs) + float(stamp.nsecs) * 1e-9


def _level_to_int(level) -> int:
    if isinstance(level, (bytes, bytearray)):
        return level[0]
    return int(level)


def _number(value: Optional[str]) -> Optional[float]:
    if value is None:
        return None
    try:
        number = float(value)
    except ValueError:
        return None
    return number if math.isfinite(number) else None


def _count(value: Optional[str]) -> Optional[int]:
    number = _number(value)
    return int(number) if number is not None and number >= 0 else None


def _time(value: Optional[str]) -> Optional[float]:
    """Timestamp [s], or None if not set (0)."""
    number = _number(value)
    return number if number is not None and number > 0 else None


def joint_fault_state_from_status(status) -> Optional[Dict[str, Any]]:
    """Parse a joint fault DiagnosticStatus; None if it is not one (or malformed)."""

    match = JOINT_FAULT_NAME.match(status.name)
    if match is None:
        return None

    values: Dict[str, list] = {}
    for kv in status.values:
        values.setdefault(kv.key.strip().lower(), []).append(kv.value)

    def first(key):
        return values[key][0] if key in values else None

    # contract: exactly one fault_count, matching the non-empty reports
    count = _count(first('fault_count'))
    reports = [r.strip() for r in values.get('fault_report', []) if r.strip()]
    if len(values.get('fault_count', [])) != 1 or count is None or count != len(reports):
        return None

    last_report = (first('last_fault_report') or '').strip()
    last_level = _count(first('last_fault_level'))

    return {
        'joint': match.group('joint'),
        'level': _level_to_int(status.level),
        'message': status.message,
        'hardware_id': status.hardware_id,
        'active': count > 0,
        'report': reports[0] if reports else '',
        'last_report': last_report,
        'last_level': last_level if last_report else None,
        'detected_at': _time(first('last_fault_detected_at')) if last_report else None,
        'cleared_at': _time(first('last_fault_cleared_at')) if last_report else None,
        'chatter_count': _count(first('last_fault_chatter_count')) if last_report else None,
        'occurrence_count': _count(first('occurrence_count')),
    }


def _changed(old: Optional[dict], new: dict) -> bool:
    return old is None or any(old.get(k) != new.get(k) for k in _STATE_KEYS)


class JointFaultHandler:
    """Keep the latest fault state per joint and forward changes to clients."""

    def __init__(self, srv: ServerBase, config=None) -> None:
        config = config or {}

        self.srv = srv
        self.topic = config.get('topic', '/diagnostics')

        # latest state per joint, and robot time of the latest diagnostics
        self.states: Dict[str, dict] = {}
        self.stamp: Optional[float] = None

        self.subscription = ros_handle.create_subscription(
            DiagnosticArray, self.topic, self.on_diagnostics_recv, queue_size=100)

        self.srv.add_route('GET', '/joint_faults', self.get_joint_faults_handler, 'get_joint_faults')

    # ros callbacks (called from the event loop)

    def on_diagnostics_recv(self, msg: DiagnosticArray) -> None:
        stamp = _stamp_to_seconds(msg.header.stamp)
        changed = {}
        for status in msg.status:
            state = joint_fault_state_from_status(status)
            if state is None:
                continue
            state['stamp'] = stamp
            previous = self.states.get(state['joint'])
            if _changed(previous, state):
                changed[state['joint']] = state
            self.states[state['joint']] = state
        if stamp > 0:
            self.stamp = stamp
        if changed:
            self.srv.schedule_task(self.send(changed))

    # transport

    async def send(self, changed: Dict[str, dict]) -> None:
        """Send the changed states (joint -> state)."""
        await self.srv.ws_send_to_all(json.dumps({
            'type': 'joint_fault_state',
            'stamp': self.stamp,
            'joints': changed,
        }))

    async def get_joint_faults_handler(self, request):
        return web.Response(text=json.dumps({
            'success': True,
            'message': '',
            'stamp': self.stamp,
            'joints': self.states,
        }))
