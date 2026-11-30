import asyncio
from aiohttp import web
import json, yaml
import re
import logging
import time
import os
import copy
import shlex
import tempfile
from typing import List

from concert_launcher import executor as exe
from concert_launcher import remote
from concert_launcher import Launcher as ProcessLauncher, RuntimePaths

from .server import ServerBase
from . import utils

from .proto import generic_pb2, process_output_pb2

class Launcher:

    def __init__(self, srv: ServerBase, config=dict()) -> None:
        
        launcher_cfg_path = config.get('launcher_config')
        
        self.cfg = None
        
        # no launcher config provided, use a default empty one
        # note: this allows dynamic process creation
        if launcher_cfg_path is None:
            self.cfg = {
                'context': {
                    'session': 'default',
                }
            }

        # path to a cache file to store additional process info (custom_commands, etc.)
        self.cache_path = config.get('cache_path', None)
        if self.cache_path is None:
            self.cache_path = os.path.expanduser('~/.cache/xbot2_gui_server/launcher_cache.yaml')
        
        # create required directory tree and cache file if it doesn't exist
        os.makedirs(os.path.dirname(self.cache_path), exist_ok=True)
        if not os.path.exists(self.cache_path):
            with open(self.cache_path, 'w') as f:
                yaml.dump({}, f)

        # launcher config provided, try to load it
        if self.cfg is None:
            if not os.path.isabs(launcher_cfg_path):
                launcher_cfg_path = os.path.join(os.path.dirname(srv.cfgpath), launcher_cfg_path)
            self.cfg = yaml.safe_load(open(launcher_cfg_path, 'r'))

        # add cached custom commands to config
        with open(self.cache_path, 'r') as f:
            cache = yaml.safe_load(f) or {}
        
        for process, data in cache.items():
            if process not in self.cfg:
                self.cfg[process] = data

        # The shared launcher configuration is the source of truth for every
        # status/command/watch client. The GUI option also covers dynamic-only
        # setups without a launcher YAML file.
        if 'runtime_dir' in config:
            self.cfg.setdefault('context', {})['runtime_dir'] = config['runtime_dir']
        RuntimePaths.from_config(self.cfg)

        # status broadcast rate (Hz)
        self.rate = 3.333
        
        # save server 
        self.srv = srv

        self.status_timeout = float(config.get('status_timeout', 5.0))
        self.status_stale_after = float(config.get('status_stale_after', 10.0))
        self.send_timeout = float(config.get('send_timeout', 2.0))
        self.command_timeout = float(config.get('command_timeout', 300.0))
        self._status_cache = {}
        self._command_launchers = {}
        self._command_tasks = set()
        self._closed = False
        self._config_lock = asyncio.Lock()

        # add routes
        self.srv.add_route('GET', f'/process/get_list', 
                           self.process_get_list_handler, f'process_launcher_get_list_handler')
        
        self.srv.add_route('POST', f'/process/custom_command',
                           self.process_custom_command_handler, f'process_custom_command_handler')
        
        self.srv.add_route('PUT', f'/process/{{name}}/command/{{command}}',
                           self.process_command_handler, f'process_launcher_cmd_handler')
        
        self.srv.add_route('PUT', f'/process/add_custom_command',
                           self.process_add_custom_command_handler, f'process_add_custom_command_handler')
        
        self.srv.add_route('PUT', f'/process/delete_custom_command/{{name}}',
                           self.process_delete_custom_command_handler, f'process_delete_custom_command_handler')
        
        self.srv.add_route('GET', f'/process/{{name}}/state',
                           self.process_state_handler, f'process_launcher_state_handler')
        
        # init stdout throttling vars
        self.proc_stdout_bytes = 0
        self.proc_stdout_prev_time = 0
        self.proc_stdout_max_kbps = 1000
        self.proc_stdout_enabled = True
        self.proc_stdout_watch_retry_delay = float(
            config.get('watch_retry_delay', 1.0))
        self.start_tasks()
        if hasattr(srv, 'app'):
            srv.app.on_cleanup.append(self.close)


    async def _log(self, message, sev=2):
        try:
            await asyncio.wait_for(self.srv.log(message, sev=sev), self.send_timeout)
        except Exception:
            logging.warning('%s', message, exc_info=True)

    async def _send_output(self, message):
        # Output transport is ancillary: it cannot fail a process operation.
        try:
            await asyncio.wait_for(self.srv.ws_send_to_all(message), self.send_timeout)
        except Exception:
            logging.warning('launcher output delivery failed', exc_info=True)

    async def stop_tasks(self):
        tasks = [self.watch_all_proc_task, self.run_task, *self.status_tasks]
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)

    def start_tasks(self):
        self._status_cache.clear()
        machines = {self.cfg[p].get('machine', 'local') for p in self.get_process_names()}
        self.status_tasks = [self.srv.schedule_task(self.poll_machine(machine))
                             for machine in machines]
        self.watch_all_proc_task = self.srv.schedule_task(self.watch_all_processes())
        self.run_task = self.srv.schedule_task(self.run())

    async def close(self, app=None):
        self._closed = True
        await self.stop_tasks()
        tasks = list(self._command_tasks)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        await asyncio.gather(*(launcher.close() for launcher in self._command_launchers.values()),
                             return_exceptions=True)
        self._command_launchers.clear()

    async def poll_machine(self, machine):
        # An unavailable host cannot delay status delivery for other hosts.
        names = [p for p in self.get_process_names()
                 if self.cfg[p].get('machine', 'local') == machine]
        cfg = copy.deepcopy({'context': self.cfg.get('context', {}),
                             **{p: self.cfg[p] for p in names}})
        launcher = ProcessLauncher(cfg)
        try:
            while True:
                try:
                    detailed = await asyncio.wait_for(
                        launcher.status(print_to_stdout=False, raise_on_unavailable=False),
                        self.status_timeout)
                    entries = {p: entry for group in detailed.values() for p, entry in group.items()}
                    states = {p: self.status_from_concert_entry(entries[p]) if p in entries else 'unknown'
                              for p in names}
                except Exception as exc:
                    states = {p: 'unknown' for p in names}
                    await self._log(f'launcher status for {machine} failed: {exc}; retrying')
                now = time.monotonic()
                self._status_cache.update({p: (state, now) for p, state in states.items()})
                await asyncio.sleep(1. / self.rate)
        finally:
            await launcher.close()

    @utils.handle_exceptions
    async def process_get_list_handler(self, request):
        
        # get process status
        # dict session -> process -> (pid, dead, exitstatus)
        status = await self.status()

        # screen session data
        proc_data = list()

        for p in self.get_process_names():

            variants = self.get_process_variants(p)
            # ``docker`` is the container field already consumed by the QML
            # launcher. Accept ``container`` as an alias in configuration so
            # the read-only web metadata remains useful with either spelling.
            container = self.cfg[p].get('docker', self.cfg[p].get('container', ''))

            proc_data.append ({
                'name': p,
                'status': status[p],
                'cmdline': variants,
                'category': self.cfg[p].get('category', 'none'),
                'cmd': self.cfg[p].get('cmd', ''),
                'docker': container,
                'machine': self.cfg[p].get('machine', 'local'),
                'visible': self.cfg[p].get('show_ui', True),
                'cmd': self.cfg[p]['cmd'],
                'docker': self.cfg[p].get('docker', ''),
                'is_custom': self.cfg[p].get('_is_custom', False),
            })

        return web.Response(text=json.dumps(proc_data))
    

    @utils.handle_exceptions
    async def process_add_custom_command_handler(self, request):
        body = await request.text()
        body = json.loads(body)

        # extract required fields
        process = body['process']
        cmd = body['cmd']
        docker = body.get('docker')
        show_ui = body.get('show_ui', False)
        machine = body['machine']
        edit = body.get('edit', False)
        previous_name = body.get('previous_name', process)

        if '@' not in machine:
            return web.json_response({'success': False, 'message': f'invalid machine {machine} (must be "user@host")'})

        if not edit and process in self.cfg.keys():
            return web.json_response({'success': False, 'message': f'process {process} already exists'})
        
        data = {'cmd': cmd, 'machine': machine, 'show_ui': show_ui, '_is_custom': True}
        if docker:
            data['docker'] = docker
        await self._update_custom_config(process, data, previous_name if edit else None)

        # return success
        return web.json_response({'success': True, 'message': f'custom command {cmd} added to process {process}'})
    

    @utils.handle_exceptions
    async def process_delete_custom_command_handler(self, request):
        
        process = request.match_info.get('name', None)

        if process not in self.cfg.keys():
            return web.json_response({'success': False, 'message': f'process {process} does not exist'})
        
        await self._update_custom_config(process, None)

        return web.json_response({'success': True, 'message': f'custom command {process} deleted'})
    

    async def _update_custom_config(self, process, data, previous_name=None):
        async with self._config_lock:
            # Validate/persist before stopping any live task. A cache I/O error
            # must leave the currently running monitoring configuration intact.
            cfg = copy.deepcopy(self.cfg)
            with open(self.cache_path) as stream:
                cache = yaml.safe_load(stream) or {}
            if previous_name is not None:
                del cfg[previous_name]
                cache.pop(previous_name, None)
            if data is None:
                del cfg[process]
                cache.pop(process, None)
            else:
                cfg[process] = data
                cache[process] = data
            staging = None
            try:
                with tempfile.NamedTemporaryFile(mode='w', dir=os.path.dirname(self.cache_path),
                                                 delete=False) as stream:
                    staging = stream.name
                    yaml.safe_dump(cache, stream)
                    stream.flush()
                    os.fsync(stream.fileno())
                os.replace(staging, self.cache_path)
            finally:
                if staging is not None and os.path.exists(staging):
                    os.unlink(staging)
            self.cfg.clear()
            self.cfg.update(cfg)
            try:
                await self.stop_tasks()
            finally:
                if not self._closed:
                    self.start_tasks()

    @utils.handle_exceptions
    async def process_state_handler(self, request: web.Request):

        process = request.match_info.get('name', None)

        msg = {
            'success': True,
            'message': 'got status',
            'type': 'proc',
            'content': 'status',
            'name': process,
            'status': (await self.status())[process]
        }

        msg = json.dumps(msg)

        return web.Response(text=json.dumps(msg))


    @utils.handle_exceptions
    async def process_command_handler(self, request: web.Request):

        process = request.match_info.get('name', None)
        cmd = request.match_info.get('command', None)

        res = dict()
        res['success'] = False
        res['message'] = 'unknown failure'

        if cmd == 'start':
            body = await request.text()
            user_params = {}
            user_variants = []
            if len(body) > 0:
                body = json.loads(body)
                user_params, user_variants = self.parse_start_options(process=process, 
                                                                      options=body['options'])
            user_params.update({'roslaunch': 'roslaunch'})
            res['success'] = await self.start(process=process, 
                                              user_params=user_params, 
                                              user_variants=user_variants)
        elif cmd == 'stop':
            res['success'] = await self.kill(process=process)
        elif cmd == 'kill':
            res['success'] = await self.kill(process=process, graceful=False)
        else:
            res['message'] = f'{cmd} command not supported'
        if not res['success']:
            await self._log(f'process_command_handler {cmd} failed ({process}): {res["message"]}', sev=2)

        return web.Response(text=json.dumps(res))
    

    @utils.handle_exceptions
    async def process_custom_command_handler(self, request):
        
        body = await request.text()
        body = json.loads(body)
        
        cmd = body['command']
        machine = body['machine']
        if machine == 'local':
            ssh = None
        else:
            ssh = await exe.default_connection_manager.get(machine)
        timeout = float(body['timeout'])

        res = dict()
        res['success'] = False
        res['message'] = 'unknown failure'
        
        try:
            fut = remote.run_cmd(ssh, cmd, timeout=None, interactive=True, throw_on_failure=False)
            ret, stdout, stderr = await asyncio.wait_for(fut=fut, timeout=timeout)
            res['success'] = ret == 0
            res['message'] = f'command "{cmd}" returned {ret}'
            res['retcode'] = ret
            res['stdout'] = stdout
            res['stderr'] = stderr
        except asyncio.exceptions.TimeoutError:
            res['message'] = f'timeout = {timeout} s expired'
        
        return web.Response(text=json.dumps(res))
        

    async def run(self):

        while True:

            await asyncio.sleep(1./self.rate)

            try:
                status = await self.status()
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                await self._log(f'launcher status failed: {exc}; retrying', sev=2)
                continue

            for p, state in status.items():

                msg = {
                    'type': 'proc_status',
                    'name': p,
                    'status': state
                }

                msg_str = json.dumps(msg)

                try:
                    await asyncio.wait_for(self.srv.udp_send_to_all(msg_str), self.send_timeout)
                except Exception as exc:
                    await self._log(f'launcher status delivery for {p} failed: {exc}; retrying')


    def get_process_names(self):
        return [k for k in self.cfg.keys() if k != 'context']
    

    def get_process_variants(self, proc):
        
        e = exe.ConfigParser(process=proc, cfg=self.cfg, level=0)
        
        variants_dict = {}

        for v in e.variants:
            v: exe.Variant = v
            ventry = {}
            ventry['name'] = v.name
            ventry['default'] = 0
            ventry['help'] = 'TBD'
            ventry['type'] = 'combo' if len(v.choices) > 1 else 'check'
            ventry['options'] = ['Default'] + v.choices
            variants_dict[v.name] = ventry

        return variants_dict


    def create_proc_printer(self, process):

        ansi_escape = re.compile(r'\x1B(?:[@-Z\\-_]|\[[0-?]*[ -/]*[@-~])')

        window_start = time.monotonic()
        window_bytes = 0
        enabled = True

        async def printer(l: str):
            
            pbmsg = generic_pb2.Message()
            pbmsg.process_output.name = process
            pbmsg.process_output.out = ansi_escape.sub('', l.strip())

            nonlocal window_start, window_bytes, enabled
            # Independent budgets keep a noisy process from silencing others.
            if time.monotonic() - window_start > 1.0:
                window_start = time.monotonic()
                window_bytes = 0
                enabled = True
            
            # compute msg size over a 1 sec window
            window_bytes += len(l.encode()) + 80  # note: 80 bytes to account for json overhead

            # too much data: send once, then skip for the rest of the window duration
            if window_bytes*8/1000 > self.proc_stdout_max_kbps:  # kbps -> Bps
                if enabled:
                    pbmsg.process_output.out = f'[launcher] process exceeding max output bandwith (max_bw = {self.proc_stdout_max_kbps}) over a 1 sec window'
                    enabled = False
                else:
                    return

            await self._send_output(pbmsg)

        return printer


    async def watch_process_output(self, process):
        launcher = ProcessLauncher(copy.deepcopy(self.cfg))
        retry_delay = self.proc_stdout_watch_retry_delay
        next_line = None
        printer = self.create_proc_printer(process)
        delivered = False

        async def forward(line):
            nonlocal next_line, delivered
            next_line += 1
            delivered = True
            await printer(line)

        try:
            while True:
                delivered = False
                try:
                    config = launcher.process(process)
                    await asyncio.wait_for(config.connect(announce=False), self.status_timeout)
                    path = shlex.quote(RuntimePaths.from_config(self.cfg, process).stdout(process))
                    _, count, _ = await remote.run_cmd(
                        config.ssh, f'if [ -f {path} ]; then wc -l < {path}; else echo 0; fi',
                        timeout=self.status_timeout)
                    count = int(count)
                    if next_line is None:
                        next_line = max(1, count - 100 + 1)
                    elif count < next_line - 1:
                        next_line = 1  # log was truncated/replaced
                    await launcher.watch(process, printer_coro_factory=lambda _: forward,
                                         num_lines=f'+{next_line}')
                    await self._log(f'process output watch for {process} ended; restarting', sev=1)
                except Exception as exc:
                    await self._log(f'process output watch for {process} failed: {exc}; restarting')
                # A healthy stream resets backoff; failed handshakes increase it.
                retry_delay = (self.proc_stdout_watch_retry_delay if delivered
                               else min(retry_delay * 2, 30.0))
                await asyncio.sleep(retry_delay)
        finally:
            await launcher.close()

    async def watch_all_processes(self):
        tasks = [asyncio.create_task(self.watch_process_output(process))
                 for process in self.get_process_names()]

        try:
            await asyncio.gather(*tasks)
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)


    async def status(self):
        now = time.monotonic()
        return {p: state if now - updated <= self.status_stale_after else 'unknown'
                for p in self.get_process_names()
                for state, updated in [self._status_cache.get(p, ('unknown', 0))]}


    @staticmethod
    def status_from_concert_entry(entry):

        if entry is None:
            return 'Stopped'

        state = entry.get('state')
        if state == 'UNAVAILABLE':
            return 'unknown'
        if state == 'STARTING' or (state is None and entry.get('run_pending')):
            return 'Waiting'
        if state == 'STOPPING' or (state is None and entry.get('kill_pending')):
            return 'Killing'
        if state == 'RUNNING':
            return 'Running'
        if state == 'STOPPED':
            return 'Stopped'
        if state in ('DEAD', 'CONFLICT'):
            return 'Killed'

        if entry.get('dead'):
            exitstatus = entry.get('exitstatus')
            return 'Stopped' if exitstatus in (0, '0', None, '-') else 'Killed'
        return 'Running'
    

    def parse_start_options(self, process, options: dict):

        user_params = {}
        user_variants = []

        vars = self.get_process_variants(proc=process)
    
        for k, v in options.items():
            if vars[k]['type'] == 'combo' and v != 'Default':
                user_variants.append(v)
            elif v:
                user_variants.append(k)

        return user_params, user_variants
    

    def _command_launcher(self, process):
        if self._closed:
            raise RuntimeError('launcher is shutting down')
        # Only overlapping dependency graphs share a mutation lock. An offline
        # graph cannot queue commands for an unrelated healthy machine.
        names = {process}
        while True:
            expanded = set(names)
            for name in self.get_process_names():
                deps = set(self.cfg[name].get('depends', []))
                if name in names or deps & names:
                    expanded.add(name)
                    expanded.update(deps)
            if expanded == names:
                break
            names = expanded
        key = frozenset(names)
        cfg = copy.deepcopy({'context': self.cfg.get('context', {}),
                             **{name: self.cfg[name] for name in names}})
        if key not in self._command_launchers:
            self._command_launchers[key] = ProcessLauncher(
                cfg, operation_timeout=self.command_timeout)
            return self._command_launchers[key]
        # Keep a stable configuration snapshot for each request while sharing
        # the graph's connection manager and mutation lock across requests.
        return ProcessLauncher(cfg, operation_timeout=self.command_timeout,
                               connection_manager=self._command_launchers[key].connection_manager)

    async def _command(self, process, operation, **kwargs):
        launcher = self._command_launcher(process)
        task = asyncio.current_task()
        self._command_tasks.add(task)
        async def on_event(proc, text):
            message = generic_pb2.Message()
            message.process_output.name = 'launcher'
            message.process_output.out = f'[{proc}] {text}'
            await self._send_output(message)
        try:
            return await getattr(launcher, operation)(process, notify_event=on_event, **kwargs)
        finally:
            self._command_tasks.discard(task)

    async def start(self, process, user_params=None, user_variants=None):
        return await self._command(process, 'execute_process',
                                   params=user_params, variants=user_variants)

    async def kill(self, process, graceful=True):
        return await self._command(process, 'kill', graceful=graceful)
