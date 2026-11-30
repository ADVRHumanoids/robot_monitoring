"""Actual GUI HTTP/WebSocket routes over two proxy-controlled SSH hosts."""
import asyncio
import json
import shlex
import time

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest
import yaml

from xbot2_gui_server.launcher import Launcher
from xbot2_gui_server.server import Xbot2WebServer
from xbot2_gui_server.proto import generic_pb2
from tests.integration.helpers import machine, unique_name, wait_until

pytestmark = pytest.mark.asyncio


@pytest.mark.parametrize("runtime_setting", ["default", "context", "gui"])
async def test_gui_status_stdout_and_commands_survive_host_disconnect(
    tmp_path, remote_a, remote_b, proxy_a, proxy_b, runtime_setting,
):
    session = unique_name('gui_live')
    a, b = unique_name('gui_a'), unique_name('gui_b')
    root = '/home/tester/' + unique_name('gui_runtime') + " files [x] ' $literal"
    roots = {a: '/tmp', b: '/tmp'} if runtime_setting == 'default' else {a: root, b: root}
    config = {'context': {'session': session}}
    options = {}
    if runtime_setting == 'context':
        config['context']['runtime_dir'] = root
    elif runtime_setting == 'gui':
        options['runtime_dir'] = root
        roots[b] = root + ' override'

    for process, host in ((a, 'A'), (b, 'B')):
        config[process] = {
            'machine': machine(host),
            'cmd': 'python3 /usr/local/bin/concert-heartbeat',
            'ready_check': 'grep -q tick-2 ' + shlex.quote(roots[process] + '/' + process + '.stdout'),
        }
    if runtime_setting == 'gui':
        config[b]['runtime_dir'] = roots[b]
    cfgpath = tmp_path / 'launcher.yaml'
    cfgpath.write_text(yaml.safe_dump(config))
    server = Xbot2WebServer()
    launcher = Launcher(server, {'launcher_config': str(cfgpath),
                                 'cache_path': str(tmp_path / 'cache.yaml'),
                                 'watch_retry_delay': 0.1,
                                 'status_timeout': 2.0,
                                 'status_stale_after': 3.0,
                                 'command_timeout': 15.0, **options})
    client = TestClient(TestServer(server.app))
    await client.start_server()
    websocket = await client.ws_connect('/ws')
    # Opt this WebSocket into the existing UDP status tunnel.
    await websocket.send_json({'type': 'request_ws_udp_tunnel'})
    statuses, outputs = [], []

    async def receive():
        async for frame in websocket:
            if isinstance(frame.data, bytes):
                message = generic_pb2.Message.FromString(frame.data)
                if message.HasField('process_output'):
                    outputs.append((time.monotonic(), message.process_output.name,
                                    message.process_output.out))
                elif message.HasField('text'):
                    payload = json.loads(message.text.text)
                    if payload.get('type') == 'proc_status':
                        statuses.append((time.monotonic(), payload['name'], payload['status']))

    receiver = asyncio.create_task(receive())
    async def command(process, action):
        response = await client.put(f'/process/{process}/command/{action}')
        assert response.status == 200
        return await response.json(content_type=None)
    def received_state(process, state, since=0):
        return any(t > since and p == process and s == state for t, p, s in statuses)
    def received_tick(process, since=0):
        return any(t > since and p == process and 'tick-' in line for t, p, line in outputs)
    async def eventually(predicate, timeout=12):
        async def check():
            return predicate()
        await wait_until(check, timeout=timeout)

    try:
        # Exercise real HTTP handlers, real tmux, real output watchers, and
        # protobuf WebSocket broadcasts simultaneously.
        assert (await command(a, 'start'))['success']
        assert (await command(b, 'start'))['success']
        await eventually(lambda: received_state(a, 'Running') and received_state(b, 'Running')
                         and received_tick(a) and received_tick(b))

        for process, observer in ((a, remote_a), (b, remote_b)):
            log = shlex.quote(roots[process] + '/' + process + '.stdout')
            wrapper = shlex.quote(roots[process] + '/concert_launcher_wrapper.bash')
            assert await observer.run(f'test -f {log} && test -x {wrapper} && echo yes') == 'yes'
            if runtime_setting != 'default':
                assert await observer.run(f'test ! -f /tmp/{process}.stdout && echo yes') == 'yes'

        outage = time.monotonic()
        await proxy_a.disable()
        await eventually(lambda: received_state(a, 'unknown', outage))
        await eventually(lambda: received_state(b, 'Running', outage) and received_tick(b, outage))
        # Failed remote requests return an error; they do not disable the route
        # or block commands for the other graph.
        assert not (await asyncio.wait_for(command(a, 'stop'), 8))['success']
        assert (await asyncio.wait_for(command(b, 'stop'), 10))['success']
        stopped = time.monotonic()
        await eventually(lambda: received_state(b, 'Stopped', stopped))
        assert (await command(b, 'start'))['success']
        await eventually(lambda: received_tick(b, stopped))

        restored = time.monotonic()
        await proxy_a.enable()
        # No server restart or explicit connection recovery call.
        await eventually(lambda: received_state(a, 'Running', restored) and received_tick(a, restored))
        assert (await command(a, 'stop'))['success']
        final_stop = time.monotonic()
        await eventually(lambda: received_state(a, 'Stopped', final_stop))
        assert (await command(a, 'start'))['success']
        await eventually(lambda: received_state(a, 'Running', final_stop) and received_tick(a, final_stop))
        assert not launcher.run_task.done()
        assert not launcher.watch_all_proc_task.done()
        assert all(not task.done() for task in launcher.status_tasks)
    finally:
        await proxy_a.enable()
        await proxy_b.enable()
        receiver.cancel()
        await asyncio.gather(receiver, return_exceptions=True)
        await websocket.close()
        await client.close()  # app cleanup must close all SSH/background tasks
        await remote_a.cleanup(session, [a])
        await remote_b.cleanup(session, [b])
        if runtime_setting != 'default':
            await remote_a.run('rm -rf -- ' + shlex.quote(roots[a]))
            await remote_b.run('rm -rf -- ' + shlex.quote(roots[b]))
        assert launcher.run_task.done()
        assert launcher.watch_all_proc_task.done()
        assert all(task.done() for task in launcher.status_tasks)
