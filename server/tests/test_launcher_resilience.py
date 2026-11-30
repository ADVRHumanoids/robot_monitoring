"""Launcher dashboard failures must not kill monitoring or swallow cancellation."""
import asyncio
import json
from pathlib import Path
import sys
from unittest import mock

SERVER_SRC = Path(__file__).parents[1] / 'src'
sys.path[:0] = [str(SERVER_SRC), str(SERVER_SRC / 'xbot2_gui_server' / 'proto')]

from xbot2_gui_server.launcher import Launcher
from xbot2_gui_server import utils


def test_status_broadcast_recovers_after_failed_poll():
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.cfg = {'worker': {'cmd': 'sleep 1'}}
        launcher.rate = 1000
        launcher.send_timeout = 0.1
        delivered = asyncio.Event()
        async def send(message):
            assert json.loads(message)['status'] == 'Running'
            delivered.set()
        launcher.srv = mock.Mock()
        launcher.srv.log = mock.AsyncMock()
        launcher.srv.udp_send_to_all = send
        launcher.status = mock.AsyncMock(side_effect=[OSError('host offline'), {'worker': 'Running'}])
        task = asyncio.create_task(launcher.run())
        try:
            await asyncio.wait_for(delivered.wait(), 1)
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        launcher.srv.log.assert_awaited_once()
    asyncio.run(scenario())


def test_explicit_status_overrides_leftover_marker_flags():
    assert Launcher.status_from_concert_entry({'state': 'UNAVAILABLE', 'run_pending': True}) == 'unknown'
    assert Launcher.status_from_concert_entry({'state': 'STOPPED', 'kill_pending': True}) == 'Stopped'
    assert Launcher.status_from_concert_entry({'state': 'DEAD', 'run_pending': True}) == 'Killed'


def test_request_and_printer_decorators_preserve_cancellation():
    async def scenario():
        for decorator in (utils.handle_exceptions, utils.print_exceptions):
            @decorator
            async def cancelled(self):
                raise asyncio.CancelledError
            try:
                await cancelled(None)
            except asyncio.CancelledError:
                pass
            else:
                raise AssertionError('cancellation swallowed')
    asyncio.run(scenario())


def test_failed_command_returns_failure_without_secondary_attribute_error():
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.srv = mock.Mock(log=mock.AsyncMock())
        launcher.send_timeout = 0.1
        launcher.kill = mock.AsyncMock(return_value=False)
        request = mock.Mock(match_info={'name': 'worker', 'command': 'stop'})
        response = await launcher.process_command_handler(request)
        assert json.loads(response.text)['success'] is False
        assert 'worker' in launcher.srv.log.call_args.args[0]
    asyncio.run(scenario())


async def wait_until(predicate, timeout=1):
    async def poll():
        while not predicate():
            await asyncio.sleep(0.005)
    await asyncio.wait_for(poll(), timeout)


def test_status_delivery_and_logging_failures_do_not_end_broadcaster():
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.cfg = {'worker': {'cmd': 'true'}}
        launcher.rate, launcher.send_timeout = 1000, 0.02
        launcher.srv = mock.Mock(log=mock.AsyncMock(side_effect=OSError('logging offline')))
        launcher.srv.udp_send_to_all = mock.AsyncMock(side_effect=[OSError('bad client'), None, None])
        launcher.status = mock.AsyncMock(return_value={'worker': 'Running'})
        task = asyncio.create_task(launcher.run())
        try:
            await wait_until(lambda: launcher.srv.udp_send_to_all.await_count >= 2)
            assert not task.done()
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
    asyncio.run(scenario())


def test_per_host_polling_and_stale_cache_do_not_block_healthy_status():
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.cfg = {'context': {'session': 'test'},
                        'bad': {'cmd': 'true', 'machine': 'u@bad'},
                        'good': {'cmd': 'true', 'machine': 'u@good'}}
        launcher.rate, launcher.status_timeout = 100, 0.05
        launcher.status_stale_after, launcher.send_timeout = 0.1, 0.02
        launcher._status_cache = {}
        launcher.srv = mock.Mock(log=mock.AsyncMock(side_effect=OSError('logging offline')))
        runtimes = []
        class Runtime:
            def __init__(self, cfg):
                self.cfg, self.closed = cfg, False
                runtimes.append(self)
            async def status(self, **kwargs):
                if 'bad' in self.cfg:
                    await asyncio.Event().wait()
                return {'test': {'good': {'state': 'RUNNING'}}}
            async def close(self):
                self.closed = True
        with mock.patch('xbot2_gui_server.launcher.ProcessLauncher', Runtime):
            tasks = [asyncio.create_task(launcher.poll_machine(host)) for host in ('u@bad', 'u@good')]
            try:
                await wait_until(lambda: 'good' in launcher._status_cache)
                assert (await launcher.status()) == {'bad': 'unknown', 'good': 'Running'}
                await asyncio.sleep(0.08)
                assert (await launcher.status())['good'] == 'Running'
                launcher._status_cache['good'] = ('Running', 0)
                assert (await launcher.status())['good'] == 'unknown'
            finally:
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
        assert all(runtime.closed for runtime in runtimes)
    asyncio.run(scenario())


def test_output_watch_retries_errors_and_eof_and_resumes_after_last_line():
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.cfg = {'context': {'session': 'test'}, 'worker': {'cmd': 'true'}}
        launcher.proc_stdout_watch_retry_delay = 0.001
        launcher.proc_stdout_max_kbps = 1000
        launcher.status_timeout, launcher.send_timeout = 0.1, 0.02
        launcher.srv = mock.Mock(log=mock.AsyncMock(side_effect=OSError('log failed')),
                                 ws_send_to_all=mock.AsyncMock())
        positions, closed = [], []
        class Runtime:
            def __init__(self, cfg):
                pass
            def process(self, name):
                return mock.Mock(ssh=None, connect=mock.AsyncMock())
            async def watch(self, process, printer_coro_factory, num_lines):
                positions.append(num_lines)
                if len(positions) == 1:
                    await printer_coro_factory(process)('first\n')
                    raise OSError('SSH lost')
                if len(positions) == 2:
                    return  # unexpected EOF must restart too
                await printer_coro_factory(process)('second\n')
                await asyncio.Event().wait()
            async def close(self):
                closed.append(True)
        with mock.patch('xbot2_gui_server.launcher.ProcessLauncher', Runtime), mock.patch(
            'xbot2_gui_server.launcher.remote.run_cmd', new=mock.AsyncMock(return_value=(0, '2', ''))
        ):
            task = asyncio.create_task(launcher.watch_process_output('worker'))
            try:
                await wait_until(lambda: launcher.srv.ws_send_to_all.await_count >= 2)
                assert positions == ['+1', '+2', '+2']
                assert not task.done()
            finally:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
        assert closed == [True]
    asyncio.run(scenario())


def test_output_budgets_are_independent_and_send_failure_does_not_stop_printer():
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.proc_stdout_max_kbps, launcher.send_timeout = 1, 0.02
        launcher.srv = mock.Mock(ws_send_to_all=mock.AsyncMock(side_effect=[OSError('client lost'), None]))
        noisy = launcher.create_proc_printer('noisy')
        healthy = launcher.create_proc_printer('healthy')
        await noisy('x' * 1000)
        await noisy('x' * 1000)  # suppressed
        await healthy('line')
        assert launcher.srv.ws_send_to_all.await_count == 2
        assert launcher.srv.ws_send_to_all.call_args.args[0].process_output.name == 'healthy'
    asyncio.run(scenario())


def test_commands_survive_failed_event_delivery_and_failed_prior_request():
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.cfg = {'context': {'session': 'test'}, 'worker': {'cmd': 'true'}}
        launcher.command_timeout, launcher.send_timeout = 1, 0.02
        launcher._closed, launcher._command_launchers, launcher._command_tasks = False, {}, set()
        launcher.srv = mock.Mock(ws_send_to_all=mock.AsyncMock(side_effect=OSError('client lost')),
                                 log=mock.AsyncMock(side_effect=OSError('log failed')))
        runtime = mock.Mock()
        async def execute(name, notify_event, **kwargs):
            await notify_event(name, 'starting')
            return True
        runtime.execute_process = execute
        runtime.kill = mock.AsyncMock(side_effect=[OSError('SSH lost'), True])
        with mock.patch('xbot2_gui_server.launcher.ProcessLauncher', return_value=runtime):
            start_request = mock.Mock(match_info={'name': 'worker', 'command': 'start'}, text=mock.AsyncMock(return_value=''))
            stop_request = mock.Mock(match_info={'name': 'worker', 'command': 'stop'})
            assert json.loads((await launcher.process_command_handler(start_request)).text)['success']
            assert not json.loads((await launcher.process_command_handler(stop_request)).text)['success']
            assert json.loads((await launcher.process_command_handler(stop_request)).text)['success']
        assert not launcher._command_tasks
    asyncio.run(scenario())


def test_unrelated_command_graph_is_not_queued_behind_hung_start():
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.cfg = {'context': {'session': 'test'},
                        'bad': {'cmd': 'true'}, 'good': {'cmd': 'true'}}
        launcher.command_timeout, launcher.send_timeout = 1, 0.02
        launcher._closed, launcher._command_launchers, launcher._command_tasks = False, {}, set()
        launcher.srv = mock.Mock(ws_send_to_all=mock.AsyncMock())
        entered = asyncio.Event()
        class Runtime:
            def __init__(self, *args, **kwargs):
                self.lock = asyncio.Lock()
            async def execute_process(self, name, **kwargs):
                async with self.lock:
                    entered.set()
                    await asyncio.Event().wait()
            async def kill(self, name, **kwargs):
                async with self.lock:
                    return True
        with mock.patch('xbot2_gui_server.launcher.ProcessLauncher', Runtime):
            task = asyncio.create_task(launcher.start('bad'))
            try:
                await entered.wait()
                assert await asyncio.wait_for(launcher.kill('good'), 0.1)
            finally:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
    asyncio.run(scenario())


def test_cache_write_failure_keeps_monitoring_configuration_and_tasks_alive(tmp_path):
    async def scenario():
        launcher = Launcher.__new__(Launcher)
        launcher.cfg = {'worker': {'cmd': 'true'}}
        launcher.cache_path = str(tmp_path / 'cache.yaml')
        (tmp_path / 'cache.yaml').write_text('{}')
        launcher._config_lock = asyncio.Lock()
        launcher._closed = False
        launcher.stop_tasks = mock.AsyncMock()
        launcher.start_tasks = mock.Mock()
        with mock.patch('xbot2_gui_server.launcher.os.replace', side_effect=OSError('disk full')):
            try:
                await launcher._update_custom_config('worker', None)
            except OSError:
                pass
            else:
                raise AssertionError('cache error swallowed')
        assert launcher.cfg == {'worker': {'cmd': 'true'}}
        launcher.stop_tasks.assert_not_awaited()
        launcher.start_tasks.assert_not_called()
        assert list(tmp_path.iterdir()) == [tmp_path / 'cache.yaml']
    asyncio.run(scenario())
