"""Tests for forwarding joint fault state from /diagnostics to frontend clients."""

import asyncio
import json
import sys
from pathlib import Path

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


SERVER_SRC = Path(__file__).parents[1] / 'src'
sys.path.insert(0, str(SERVER_SRC))

import xbot2_gui_server.joint_faults as joint_faults  # noqa: E402


def fault_status(joint, report='', *, level=None, last='', last_level=2, detected_at=0.0,
                 cleared_at=0.0, chatter=0, occurrences=0):
    """A joint fault status as published by XBot2 through ros2_io (%f numbers)."""
    if level is None:
        level = last_level if report else 0
    return DiagnosticStatus(
        level=bytes([level]),
        name=f'/xbot/joint/{joint}/fault',
        message='msg',
        hardware_id=f'{joint}_actuator',
        values=[
            KeyValue(key='fault_count', value=f'{1 if report else 0:f}'),
            KeyValue(key='occurrence_count', value=f'{occurrences:f}'),
            KeyValue(key='last_fault_level', value=f'{last_level:f}'),
            KeyValue(key='last_fault_detected_at', value=f'{detected_at:f}'),
            KeyValue(key='last_fault_cleared_at', value=f'{cleared_at:f}'),
            KeyValue(key='last_fault_chatter_count', value=f'{chatter:f}'),
            KeyValue(key='fault_report', value=report),
            KeyValue(key='last_fault_report', value=last),
        ],
    )


def diagnostics(stamp, *statuses):
    msg = DiagnosticArray()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
    msg.status = list(statuses)
    return msg


class FakeRosHandle:

    def __init__(self):
        self.subscriptions = {}

    def create_subscription(self, msg_class, topic, callback, queue_size):
        self.subscriptions[topic] = (msg_class, callback, queue_size)
        return topic


class FakeServer:

    def __init__(self):
        self.messages = []
        self.routes = {}
        self.tasks = []

    def schedule_task(self, coroutine):
        task = asyncio.ensure_future(coroutine)
        self.tasks.append(task)
        return task

    def add_route(self, method, path, handler, name):
        self.routes[(method, path)] = handler

    async def ws_send_to_all(self, message):
        self.messages.append(json.loads(message))

    def take(self, type_):
        taken = [m for m in self.messages if m['type'] == type_]
        self.messages = [m for m in self.messages if m['type'] != type_]
        return taken


def run_with_handler(scenario, config=None):
    async def main():
        fake_ros = FakeRosHandle()
        fake_server = FakeServer()
        original = joint_faults.ros_handle
        joint_faults.ros_handle = fake_ros
        try:
            handler = joint_faults.JointFaultHandler(fake_server, config or {})
            await scenario(handler, fake_server, fake_ros)
        finally:
            joint_faults.ros_handle = original
            for task in fake_server.tasks:
                task.cancel()
            await asyncio.gather(*fake_server.tasks, return_exceptions=True)
    asyncio.run(main())


async def settle():
    for _ in range(5):
        await asyncio.sleep(0)


def test_parse_joint_fault_status():
    state = joint_faults.joint_fault_state_from_status(
        fault_status('knee', 'DuPhOc', last='DuPhOc', detected_at=1797584400.123456,
                     chatter=3, occurrences=2))
    assert state == {
        'joint': 'knee',
        'level': 2,
        'message': 'msg',
        'hardware_id': 'knee_actuator',
        'active': True,
        'report': 'DuPhOc',
        'last_report': 'DuPhOc',
        'last_level': 2,
        'detected_at': 1797584400.123456,
        'cleared_at': None,
        'chatter_count': 3,
        'occurrence_count': 2,
    }


def test_parse_ignores_other_and_malformed_statuses():
    parse = joint_faults.joint_fault_state_from_status
    other = fault_status('knee')
    other.name = '/xbot/joint/knee/joint_status'
    assert parse(other) is None

    inconsistent = fault_status('knee', 'DuPhOc')
    inconsistent.values[0].value = '0.000000'  # fault_count does not match the report
    assert parse(inconsistent) is None

    healthy = parse(fault_status('knee'))
    assert healthy['active'] is False and healthy['last_report'] == ''
    assert healthy['detected_at'] is None and healthy['chatter_count'] is None


def test_forwards_changes_only():
    async def scenario(handler, server, ros):
        assert ros.subscriptions['/diagnostics'][0] is DiagnosticArray
        recv = handler.on_diagnostics_recv

        # first heartbeat: every joint is new
        recv(diagnostics(10.0, fault_status('j1'), fault_status('j2')))
        await settle()
        [msg] = server.take('joint_fault_state')
        assert msg['stamp'] == 10.0 and set(msg['joints']) == {'j1', 'j2'}

        # same state again: nothing sent
        recv(diagnostics(11.0, fault_status('j1'), fault_status('j2')))
        await settle()
        assert server.messages == []
        assert handler.stamp == 11.0

        # fault detected on j2
        raised = fault_status('j2', 'DuPhOc', last='DuPhOc', detected_at=11.5, occurrences=1)
        recv(diagnostics(11.5, raised))
        await settle()
        [msg] = server.take('joint_fault_state')
        assert list(msg['joints']) == ['j2']
        assert msg['joints']['j2']['active'] and msg['joints']['j2']['detected_at'] == 11.5

        # chatter count update
        recv(diagnostics(12.5, fault_status('j2', 'DuPhOc', last='DuPhOc', detected_at=11.5,
                                           chatter=4, occurrences=1)))
        await settle()
        [msg] = server.take('joint_fault_state')
        assert msg['joints']['j2']['chatter_count'] == 4

        # clear
        recv(diagnostics(14.0, fault_status('j2', last='DuPhOc', detected_at=11.5, cleared_at=13.2,
                                           chatter=4, occurrences=1)))
        await settle()
        [msg] = server.take('joint_fault_state')
        cleared = msg['joints']['j2']
        assert not cleared['active'] and cleared['last_report'] == 'DuPhOc'
        assert cleared['cleared_at'] == 13.2

        # full state for new clients
        response = await server.routes[('GET', '/joint_faults')](None)
        body = json.loads(response.text)
        assert body['success'] and body['stamp'] == 14.0
        assert set(body['joints']) == {'j1', 'j2'} and body['joints']['j2'] == cleared

    run_with_handler(scenario)

