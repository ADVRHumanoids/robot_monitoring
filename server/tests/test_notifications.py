"""Tests for notifications: kept history, /notifications, and the failures
the launcher and the plugin handler report."""

import asyncio
import json
import sys
from pathlib import Path
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer


SERVER_SRC = Path(__file__).parents[1] / "src"
PROTO_SRC = SERVER_SRC / "xbot2_gui_server" / "proto"
sys.path[:0] = [str(SERVER_SRC), str(PROTO_SRC)]

from xbot2_gui_server.server import Xbot2WebServer  # noqa: E402


class FakeServer:
    """Records log() calls"""

    def __init__(self):
        self.logged = []

    async def log(self, txt, sev=0, source='server', action=None, key=None):
        self.logged.append(dict(txt=txt, sev=sev, source=source, action=action, key=key))


def test_log_keeps_history_served_by_notifications_route():
    async def scenario():
        server = Xbot2WebServer()
        await server.log('first')
        await server.log('planner exited with code 1', sev=2, source='process',
                         action={'page': 'Process', 'target': 'planner'}, key='process:planner')

        client = TestClient(TestServer(server.app))
        await client.start_server()

        async def get(url):
            # the server answers JSON as text/plain, like its other routes
            return json.loads(await (await client.get(url)).text())

        try:
            everything = await get('/notifications')
            newer = await get('/notifications?since=1')
            other_run = await get('/notifications?since=2&server_id=another-run')
        finally:
            await client.close()

        assert everything['seq'] == 2
        assert [n['txt'] for n in everything['notifications']] == ['first', 'planner exited with code 1']
        last = everything['notifications'][-1]
        assert last['type'] == 'server_log'
        assert last['severity'] == 2
        assert last['source'] == 'process'
        assert last['action'] == {'page': 'Process', 'target': 'planner'}
        assert last['key'] == 'process:planner'
        assert last['server_id'] == everything['server_id']

        assert [n['seq'] for n in newer['notifications']] == [2]
        # a seq from another server run is ignored: everything is returned
        assert len(other_run['notifications']) == 2

    asyncio.run(scenario())


def test_history_is_bounded():
    async def scenario():
        server = Xbot2WebServer()
        for i in range(250):
            await server.log(f'message {i}')
        assert len(server.notifications) == 200
        assert server.notifications[0]['txt'] == 'message 50'

    asyncio.run(scenario())


def test_launcher_reports_process_failure_once_and_not_at_start():
    from xbot2_gui_server.launcher import Launcher

    srv = FakeServer()
    launcher = SimpleNamespace(srv=srv, reported_status={}, status_entries={})
    report = lambda status: asyncio.run(Launcher.report_status_changes(launcher, status))

    # already killed when first seen: baseline, not news
    report({'planner': 'Killed', 'robot': 'Running'})
    assert srv.logged == []

    report({'planner': 'Running', 'robot': 'Running'})
    launcher.status_entries['planner'] = {'exitstatus': 1}
    report({'planner': 'Killed', 'robot': 'Running'})
    report({'planner': 'Killed', 'robot': 'Running'})

    # unreachable does not overwrite the last known status
    report({'planner': 'unknown', 'robot': 'unknown'})
    report({'planner': 'Killed', 'robot': 'Killed'})

    assert [(m['txt'], m['sev'], m['key']) for m in srv.logged] == [
        ('planner exited with code 1', 2, 'process:planner'),
        ('robot stopped unexpectedly', 2, 'process:robot'),
    ]
    assert srv.logged[0]['action'] == {'page': 'Process', 'target': 'planner'}


def test_launcher_reports_machine_outage_and_recovery():
    from xbot2_gui_server.launcher import Launcher

    srv = FakeServer()
    launcher = SimpleNamespace(srv=srv, machines_down=set())
    report = lambda answering: asyncio.run(
        Launcher.report_machine(launcher, 'mock@perception', ['sensors', 'planner'], answering))

    report(True)
    report(False)
    report(False)
    report(True)

    assert [(m['txt'], m['sev']) for m in srv.logged] == [
        ('mock@perception not answering: sensors, planner unreachable', 1),
        ('mock@perception answering again', 0),
    ]
    assert {m['key'] for m in srv.logged} == {'machine:mock@perception'}


def test_plugin_handler_reports_aborts():
    from xbot2_gui_server.plugin import PluginHandler

    srv = FakeServer()
    handler = SimpleNamespace(srv=srv, reported_state={})
    stats = lambda **states: [SimpleNamespace(name=n, state=s) for n, s in states.items()]
    report = lambda **states: asyncio.run(PluginHandler.report_state_changes(handler, stats(**states)))

    report(homing='Aborted', ros_control='Running')     # baseline
    report(homing='Aborted', ros_control='Running')
    report(homing='Running', ros_control='Aborted')
    report(homing='InitFailed', ros_control='Aborted')

    assert [m['txt'] for m in srv.logged] == [
        'plugin ros_control aborted',
        'plugin homing failed to initialize',
    ]
    assert all(m['sev'] == 2 and m['source'] == 'plugins' for m in srv.logged)


def test_launcher_tracks_when_status_changed():
    from xbot2_gui_server.launcher import Launcher

    launcher = SimpleNamespace(known_status={}, status_since={}, unseen=set())
    track = lambda status, now: Launcher.track_status_since(launcher, status, now)

    # the first status seen is not a change: no time
    track({'planner': 'Running', 'logger': 'Running'}, 100)
    assert launcher.status_since == {}

    # a change seen here gets its time; an unchanged status keeps it
    track({'planner': 'Killed', 'logger': 'Running'}, 110)
    track({'planner': 'Killed', 'logger': 'Running'}, 120)
    assert launcher.status_since == {'planner': 110}

    # unknown (machine not answering) is not a status; back unchanged, the time stays
    track({'planner': 'unknown'}, 130)
    track({'planner': 'Killed'}, 140)
    assert launcher.status_since['planner'] == 110

    # changed during an outage: when is not known
    track({'logger': 'unknown'}, 150)
    track({'logger': 'Stopped'}, 160)
    assert 'logger' not in launcher.status_since

    # and the next change seen is timed again
    track({'logger': 'Running'}, 170)
    assert launcher.status_since['logger'] == 170


def test_launcher_exit_code_only_for_ended_processes():
    from xbot2_gui_server.launcher import Launcher

    launcher = SimpleNamespace(status_entries={
        'planner': {'exitstatus': '3'},
        'logger': {'exitstatus': None},
        'robot': {'exitstatus': 0},
        'sensors': {'exitstatus': '-'},
    })
    code = lambda p, status: Launcher.exit_code(launcher, p, status)

    assert code('planner', 'Killed') == 3
    assert code('planner', 'Running') is None
    assert code('robot', 'Stopped') == 0
    assert code('logger', 'Killed') is None
    assert code('sensors', 'Killed') is None
    assert code('missing', 'Killed') is None
