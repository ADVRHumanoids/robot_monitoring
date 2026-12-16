"""Tests for exclusive resources: what the server reports about processes that
cannot start, and start refused or forced."""

import asyncio
import json
import sys
from pathlib import Path
from unittest import mock

SERVER_SRC = Path(__file__).parents[1] / "src"
PROTO_SRC = SERVER_SRC / "xbot2_gui_server" / "proto"
sys.path[:0] = [str(SERVER_SRC), str(PROTO_SRC)]

from concert_launcher.errors import ResourceConflictError  # noqa: E402
from xbot2_gui_server.launcher import Launcher  # noqa: E402


CFG = {
    'context': {'session': 'robot',
                'resources': {'arm_control': 'Sends commands to the arm joints'}},
    'robot': {'cmd': 'robot'},
    'controller': {'cmd': 'controller', 'depends': ['robot'], 'resources': ['arm_control']},
    'teleop': {'cmd': 'teleop', 'resources': ['arm_control']},
    'planner': {'cmd': 'planner', 'depends': ['controller']},
}


class FakeServer:
    def __init__(self):
        self.logged = []

    async def log(self, txt, sev=0, source='server', action=None, key=None):
        self.logged.append(txt)

    async def ws_send_to_all(self, msg):
        pass


def make_launcher(status):
    launcher = Launcher.__new__(Launcher)
    launcher.cfg = CFG
    launcher.status_cache = dict(status)
    launcher.srv = FakeServer()
    return launcher


class FakeRequest:
    def __init__(self, name, command, body):
        self.match_info = {'name': name, 'command': command}
        self._body = json.dumps(body)

    async def text(self):
        return self._body


def test_resources_with_descriptions():
    launcher = make_launcher({})
    assert launcher.resources_of('controller') == [
        {'name': 'arm_control', 'description': 'Sends commands to the arm joints'}]
    assert launcher.resources_of('robot') == []


def test_blocked_by_a_running_holder_with_its_status():
    launcher = make_launcher({'teleop': 'Running', 'controller': 'Stopped', 'robot': 'Stopped'})
    assert launcher.blocked_by('controller') == [
        {'resource': 'arm_control', 'holder': 'teleop', 'holder_status': 'Running', 'via': None}]
    # through the dependency the start would launch
    assert launcher.blocked_by('planner') == [
        {'resource': 'arm_control', 'holder': 'teleop', 'holder_status': 'Running',
         'via': 'controller'}]
    assert launcher.blocked_by('robot') == []


def test_stopped_and_killed_holders_hold_nothing_unreachable_ones_do():
    for status, blocked in (('Stopped', False), ('Killed', False),
                            ('unknown', True), ('Waiting', True), ('Killing', True)):
        launcher = make_launcher({'teleop': status})
        assert bool(launcher.blocked_by('controller')) == blocked, status


def test_a_running_process_is_not_blocked_by_the_one_it_blocks():
    # both run (one was force started): neither is reported as blocked
    launcher = make_launcher({'teleop': 'Running', 'controller': 'Running', 'robot': 'Running'})
    assert launcher.blocked_by('controller') == []
    assert launcher.blocked_by('teleop') == []


def test_an_invalid_config_blocks_nothing():
    launcher = make_launcher({})
    launcher.cfg = dict(CFG, broken={'cmd': 'x', 'depends': ['missing'], 'resources': ['arm_control']})
    assert launcher.blocked_by('broken') == []


def test_refused_start_answers_why_and_logs_it():
    launcher = make_launcher({'teleop': 'Running'})
    refusal = ResourceConflictError('controller', [
        {'resource': 'arm_control', 'holder': 'teleop', 'holder_state': 'RUNNING', 'via': None}])
    with mock.patch('xbot2_gui_server.launcher.ConcertLauncher.execute_process',
                    side_effect=refusal) as execute:
        response = asyncio.run(launcher.process_command_handler(
            FakeRequest('controller', 'start', {'options': {}})))
    res = json.loads(response.text)
    assert res['success'] is False
    assert res['message'] == 'cannot start controller: arm_control is held by teleop'
    assert res['blocked_by'] == [
        {'resource': 'arm_control', 'holder': 'teleop', 'holder_status': 'Running', 'via': None}]
    assert execute.call_args.kwargs['force'] is False
    assert launcher.srv.logged == ['start controller failed: cannot start controller: '
                                   'arm_control is held by teleop']


def test_force_start_is_passed_to_the_launcher():
    launcher = make_launcher({'teleop': 'Running'})
    with mock.patch('xbot2_gui_server.launcher.ConcertLauncher.execute_process',
                    return_value=True) as execute:
        response = asyncio.run(launcher.process_command_handler(
            FakeRequest('controller', 'start', {'options': {}, 'force': True})))
    res = json.loads(response.text)
    assert res == {'success': True, 'message': 'start controller: done'}
    assert execute.call_args.kwargs['force'] is True
