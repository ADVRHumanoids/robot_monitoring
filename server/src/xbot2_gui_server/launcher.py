import asyncio
from aiohttp import web
import json, yaml
import re
import time
import os
from typing import List

from concert_launcher import executor as exe
from concert_launcher import remote
from concert_launcher import Launcher as ConcertLauncher
from concert_launcher.connections import default_connection_manager
from concert_launcher.errors import RemoteConnectionError
try:
    # exclusive resources (processes that cannot run together); an older
    # concert_launcher has none: no process is ever blocked
    from concert_launcher import conflicts
    from concert_launcher.errors import ResourceConflictError
except ImportError:
    conflicts = None
    ResourceConflictError = None

from .server import ServerBase
from . import utils

import logging
logger = logging.getLogger(__name__)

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

        # status broadcast rate (Hz), and the latest polled status (process -> status)
        self.rate = 3.333
        self.status_cache = dict()

        # for notifications: raw concert entries (exit status), the last known
        # status of each process (never 'unknown'), machines not answering
        self.status_entries = dict()
        self.reported_status = dict()
        self.machines_down = set()

        # when each process changed to its status (epoch seconds), only for
        # changes seen here; see track_status_since
        self.known_status = dict()
        self.status_since = dict()
        self.unseen = set()
        
        # save server 
        self.srv = srv

        # schedule tasks
        self.start_tasks()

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
        
        # stdout throttling, per process (see create_proc_printer)
        self.proc_stdout_max_kbps = 1000
        self.proc_stdout_watch_retry_delay = float(
            config.get('watch_retry_delay', 1.0))


    async def stop_tasks(self):
        tasks_to_cancel = [self.watch_all_proc_task, self.run_task]
        tasks_to_cancel = [t for t in tasks_to_cancel if t is not None and not t.done()]
        for task in tasks_to_cancel:
            task.cancel()
        await asyncio.gather(*tasks_to_cancel, return_exceptions=True)


    def start_tasks(self):
        self.status_cache = dict()  # processes may have changed
        self.reported_status = dict()
        self.machines_down = set()
        self.known_status = dict()
        self.status_since = dict()
        self.unseen = set()
        self.watch_all_proc_task = self.srv.schedule_task(self.watch_all_processes())
        self.run_task = self.srv.schedule_task(self.run())



    @utils.handle_exceptions
    async def process_get_list_handler(self, request):
        
        # latest polled status (a dead host must not delay the answer)
        status = await self.cached_status(self.get_process_names())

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
                'cmd': self.cfg[p].get('cmd', ''),
                'docker': container,
                'machine': self.cfg[p].get('machine', 'local'),
                'visible': self.cfg[p].get('show_ui', True),
                'category': self.cfg[p].get('category', 'default'),
                'is_custom': self.cfg[p].get('_is_custom', False),
                'depends': list(self.cfg[p].get('depends', [])),
                'exit_code': self.exit_code(p, status[p]),
                'since': self.status_since.get(p),
                'resources': self.resources_of(p),
                'blocked_by': self.blocked_by(p),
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
        
        # remove previous name (we support renaming processes)
        if edit:
            del self.cfg[previous_name]
        
        # add custom command to config
        self.cfg[process] = {
            'cmd': cmd,
            'machine': machine,
            'show_ui': show_ui,
            '_is_custom': True,
        }

        if docker is not None and docker != '':
            self.cfg[process]['docker'] = docker

        # add custom command to cache file for persistence across server restarts
        with open(self.cache_path, 'r') as f:
            cache = yaml.safe_load(f) or {}

        cache[process] = self.cfg[process]

        with open(self.cache_path, 'w') as f:
            yaml.dump(cache, f)

        # restart tasks to pick up new config (note: this is required to update the process list and status)
        await self.stop_tasks()
        self.start_tasks()

        # return success
        return web.json_response({'success': True, 'message': f'custom command {cmd} added to process {process}'})
    

    @utils.handle_exceptions
    async def process_delete_custom_command_handler(self, request):
        
        process = request.match_info.get('name', None)

        if process not in self.cfg.keys():
            return web.json_response({'success': False, 'message': f'process {process} does not exist'})
        
        # cancel tasks using self.cfg 
        await self.stop_tasks()

        # remove custom command from config
        del self.cfg[process]

        # remove custom command from cache file for persistence across server restarts
        with open(self.cache_path, 'r') as f:
            cache = yaml.safe_load(f) or {}

        if process in cache:
            del cache[process]

        with open(self.cache_path, 'w') as f:
            yaml.dump(cache, f)

        self.start_tasks()

        return web.json_response({'success': True, 'message': f'custom command {process} deleted'})
    

    @utils.handle_exceptions
    async def process_state_handler(self, request: web.Request):

        process = request.match_info.get('name', None)

        msg = {
            'success': True,
            'message': 'got status',
            'type': 'proc',
            'content': 'status',
            'name': process,
            'status': (await self.cached_status([process]))[process]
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
            force = False
            if len(body) > 0:
                body = json.loads(body)
                user_params, user_variants = self.parse_start_options(process=process, 
                                                                      options=body.get('options', {}))
                # start even if another process holds a resource it needs
                force = bool(body.get('force', False))
            user_params.update({'roslaunch': 'roslaunch'})
            try:
                res['success'] = await self.start(process=process, 
                                                  user_params=user_params, 
                                                  user_variants=user_variants,
                                                  force=force)
            except Exception as e:
                if ResourceConflictError is None or not isinstance(e, ResourceConflictError):
                    raise
                # refused, nothing started: the GUI can offer force start
                res['message'] = str(e)
                res['blocked_by'] = self.blocked_by_entries(e.blockers)
        elif cmd == 'stop':
            res['success'] = await self.kill(process=process)
        elif cmd == 'kill':
            res['success'] = await self.kill(process=process, graceful=False)
        else:
            res['message'] = f'{cmd} command not supported'
        if res['success']:
            res['message'] = f'{cmd} {process}: done'
        else:
            await self.srv.log(f'{cmd} {process} failed: {res["message"]}', sev=2, source='process',
                               action={'page': 'Process', 'target': process})

        return web.Response(text=json.dumps(res))
    

    @utils.handle_exceptions
    async def process_custom_command_handler(self, request):
        
        body = await request.text()
        body = json.loads(body)
        
        cmd = body['command']
        machine = body['machine']
        timeout = float(body['timeout'])

        res = dict()
        res['success'] = False
        res['message'] = 'unknown failure'

        async def run_cmd():
            # the launcher's shared connection: reconnects if the cached one died
            ssh = await default_connection_manager.get(machine)
            return await remote.run_cmd(ssh, cmd, interactive=True, throw_on_failure=False)

        try:
            ret, stdout, stderr = await asyncio.wait_for(run_cmd(), timeout=timeout)
            res['success'] = True 
            res['message'] = f'command "{cmd}" returned {ret}'
            res['retcode'] = ret
            res['stdout'] = stdout
            res['stderr'] = stderr
        except asyncio.exceptions.TimeoutError:
            res['message'] = f'timeout = {timeout} s expired'
        except RemoteConnectionError as e:
            await default_connection_manager.invalidate(e.machine)
            res['message'] = str(e)
        
        return web.Response(text=json.dumps(res))
        

    async def run(self):
        # one poll loop per machine: a host that does not answer (status waits for
        # it up to its deadline) must not slow down the status of the others
        groups = dict()
        for p in self.get_process_names():
            groups.setdefault(self.get_process_machine(p), []).append(p)
        await asyncio.gather(*(self.poll_machine(m, names) for m, names in groups.items()))


    def get_process_machine(self, process):
        try:
            machine = exe.ConfigParser(process=process, cfg=self.cfg, level=0).machine
        except Exception:
            machine = self.cfg[process].get('machine')
        return machine or 'local'


    async def poll_machine(self, machine, names):

        errors = utils.ThrottledLog(logger, f'launcher status ({machine})')
        slow = {'count': 0, 'last': 0.0}

        while True:

            await asyncio.sleep(1./self.rate)

            try:
                t0 = time.monotonic()
                status = await self.status(names)
                elapsed = time.monotonic() - t0
                if elapsed > 1.0:
                    # a slow poll delays this machine's updates (see client staleness
                    # timer); a host that is down is slow on every poll: throttled
                    slow['count'] += 1
                    if time.monotonic() - slow['last'] > 30.0:
                        logger.warning('launcher status poll of %s took %.2f s (%d slow polls)',
                                       machine, elapsed, slow['count'])
                        slow['last'] = time.monotonic()
                        slow['count'] = 0
                errors.ok()
            except asyncio.CancelledError:
                raise
            except Exception as e:
                errors.error(e)
                # not the last known status: the requests answer from the cache
                self.status_cache.update({p: 'unknown' for p in names})
                self.track_status_since({p: 'unknown' for p in names})
                await self.report_machine(machine, names, answering=False)
                continue

            self.status_cache.update(status)
            self.track_status_since(status)
            await self.report_machine(machine, names, answering=True)
            await self.report_status_changes(status)

            for p in names:

                msg = {
                    'type': 'proc_status',
                    'name': p,
                    'status': status[p],
                    'exit_code': self.exit_code(p, status[p]),
                    'since': self.status_since.get(p),
                    'blocked_by': self.blocked_by(p),
                }

                msg_str = json.dumps(msg)

                await self.srv.udp_send_to_all(msg_str)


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

        # throttle window of this process only: a chatty process MUST NOT mute the others
        window = {'start': 0.0, 'bytes': 0, 'enabled': True}

        @utils.print_exceptions
        async def printer(l: str):

            pbmsg = generic_pb2.Message()
            pbmsg.process_output.name = process
            pbmsg.process_output.out = ansi_escape.sub('', l.strip())

            # throttle logic
            if time.time() - window['start'] > 1.0:
                window['start'] = time.time()
                window['bytes'] = 0
                window['enabled'] = True

            # compute msg size over a 1 sec window
            window['bytes'] += len(l) + 80  # note: 80 bytes to account for json overhead

            # too much data: send once, then skip for the rest of the window duration
            if window['bytes']*8/1000 > self.proc_stdout_max_kbps:  # kbps -> Bps
                if window['enabled']:
                    pbmsg.process_output.out = f'[launcher] process exceeding max output bandwith (max_bw = {self.proc_stdout_max_kbps}) over a 1 sec window'
                    window['enabled'] = False
                else:
                    return

            await self.srv.ws_send_to_all(pbmsg)

        return printer


    async def watch_process_output(self, process, history_lines=100):
        """Stream the output of process to the clients, for ever: after a failure
        (e.g. connection to its host lost) retry with backoff, resuming at the first
        line not yet sent, so that the output written meanwhile is not lost."""

        class LogTruncated(Exception):
            pass

        printer = self.create_proc_printer(process)
        base_delay = self.proc_stdout_watch_retry_delay
        delay = base_delay
        num_lines = history_lines  # tail position: last N lines, or '+N' (from line N)
        failures = 0               # consecutive

        while True:

            pos = {'first': None, 'sent': 0}  # first line of the log tailed, lines sent

            def on_history(name, count):
                # called once connected, before tailing a log of count lines; returns
                # the absolute tail position, so that lines appended meanwhile
                # cannot shift it
                nonlocal failures
                if isinstance(num_lines, str):
                    first = int(num_lines[1:])
                    if count < first - 1:
                        # shorter than when we left it: rewritten (process restarted)
                        raise LogTruncated()
                else:
                    first = max(count - num_lines, 0) + 1
                pos['first'] = first
                if failures:
                    self.srv.schedule_task(self.srv.log(
                        f'process output watch for {process} resumed', sev=0, source='process',
                        key=f'watch:{process}'))
                    failures = 0
                return f'+{first}'

            async def print_line(line):
                await printer(line)
                pos['sent'] += 1

            t0 = time.monotonic()
            error = None
            try:
                await ConcertLauncher(self.cfg, connection_manager=default_connection_manager).watch(
                    process,
                    printer_coro_factory=lambda _: print_line,
                    num_lines=num_lines,
                    on_history=on_history)
            except asyncio.CancelledError:
                raise
            except LogTruncated:
                num_lines = history_lines
                continue
            except Exception as e:
                error = e

            # resume after the last line sent
            if pos['first'] is not None:
                num_lines = f"+{pos['first'] + pos['sent']}"

            # a watch that worked for a while restarts the backoff
            if pos['sent'] > 0 or time.monotonic() - t0 > 10.0:
                delay = base_delay

            # tell the clients once per outage (a dead host fails every retry)
            failures += 1
            if failures == 1:
                message = (f'process output watch for {process} ended; restarting' if error is None
                           else f'process output watch for {process} failed: '
                                f'{error.__class__.__name__} {error}; retrying')
                await self.srv.log(message, sev=1 if error is None else 2, source='process',
                                   key=f'watch:{process}')
            else:
                logger.debug(f'process output watch for {process} failed again ({failures}): {error}')

            await asyncio.sleep(delay)
            delay = min(delay * 2, 30.0)


    async def watch_all_processes(self):
        tasks = [asyncio.create_task(self.watch_process_output(process))
                 for process in self.get_process_names()]

        try:
            await asyncio.gather(*tasks)
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)


    async def cached_status(self, names):
        """Latest polled status of names (polled now if not polled yet)"""
        missing = [p for p in names if p not in self.status_cache]
        if missing:
            self.status_cache.update(await self.status(missing))
        return {p: self.status_cache[p] for p in names}


    async def status(self, names=None):
        """process -> status of names (default: all), polled now"""

        if names is None:
            names = self.get_process_names()

        status = await exe.status(process=list(names), cfg=self.cfg, print_to_stdout=False)

        # translate to proc -> detailed concert_launcher status
        proc_status = {}
        for s, sdict in status.items():
            proc_status.update(**sdict)

        self.status_entries.update(proc_status)

        ret = {}

        # translate to readable names
        for p in names:
            ret[p] = self.status_from_concert_entry(proc_status.get(p))

        return ret


    def track_status_since(self, status, now=None):
        """Record when each process changed status, for 'exited at' and
        'running since'. Only changes seen here count: the first status after
        start is not one, and a change across an outage (the machine not
        answering) has no known time."""

        now = time.time() if now is None else now

        for p, new in status.items():

            if new == 'unknown':
                self.unseen.add(p)
                continue

            across_outage = p in self.unseen
            self.unseen.discard(p)
            old = self.known_status.get(p)
            self.known_status[p] = new

            if old is None or old == new:
                continue

            if across_outage:
                self.status_since.pop(p, None)
            else:
                self.status_since[p] = now


    def exit_code(self, process, status):
        """Exit code of a process that ended, None otherwise or if unknown"""

        if status not in ('Killed', 'Stopped'):
            return None
        code = (self.status_entries.get(process) or {}).get('exitstatus')
        try:
            return int(code)
        except (TypeError, ValueError):
            return None


    async def report_status_changes(self, status):
        """Notify clients when a process fails (a status change, not a status)"""

        for p, new in status.items():

            if new == 'unknown':
                # unreachable is reported per machine; keep the last known status
                continue

            old = self.reported_status.get(p)
            self.reported_status[p] = new

            # the first status seen after start is a baseline, not news
            if old is None or old == new or new != 'Killed':
                continue

            code = (self.status_entries.get(p) or {}).get('exitstatus')
            reason = (f'exited with code {code}' if code not in (None, '-', 0, '0')
                      else 'stopped unexpectedly')

            await self.srv.log(f'{p} {reason}', sev=2, source='process',
                               action={'page': 'Process', 'target': p},
                               key=f'process:{p}')


    async def report_machine(self, machine, names, answering):
        """Notify clients when a machine stops or starts answering status polls"""

        if not answering and machine not in self.machines_down:
            self.machines_down.add(machine)
            await self.srv.log(f'{machine} not answering: {", ".join(names)} unreachable',
                               sev=1, source='process',
                               action={'page': 'Process'},
                               key=f'machine:{machine}')

        elif answering and machine in self.machines_down:
            self.machines_down.discard(machine)
            await self.srv.log(f'{machine} answering again', sev=0, source='process',
                               action={'page': 'Process'},
                               key=f'machine:{machine}')


    @staticmethod
    def status_from_concert_entry(entry):

        if entry is None:
            return 'Stopped'

        state = entry.get('state')
        if state == 'STARTING' or entry.get('run_pending'):
            return 'Waiting'
        if state == 'STOPPING' or entry.get('kill_pending'):
            return 'Killing'
        if state == 'RUNNING':
            return 'Running'
        if state == 'STOPPED':
            return 'Stopped'
        if state == 'UNAVAILABLE':
            return 'unknown'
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
    

    def launcher_states(self):
        """process -> concert_launcher state, from the latest polled status"""
        states = {'Running': 'RUNNING', 'Waiting': 'STARTING', 'Killing': 'STOPPING',
                  'unknown': 'UNAVAILABLE', 'Stopped': 'STOPPED', 'Killed': 'DEAD'}
        return {p: states.get(s, 'STOPPED') for p, s in self.status_cache.items()}


    def resources_of(self, process):
        """[{name, description}] of the resources process uses"""
        if conflicts is None:
            return []
        try:
            described = conflicts.descriptions(self.cfg)
            return [{'name': r, 'description': described.get(r, '')}
                    for r in conflicts.resources_of(self.cfg, process)]
        except Exception as e:
            logger.warning(f'resources of {process}: {e}')
            return []


    def blocked_by(self, process):
        """why process cannot start now: [{resource, holder, holder_status,
        via}], empty when it can (or when it runs: it holds what it needs)"""
        if conflicts is None:
            return []
        try:
            return self.blocked_by_entries(
                conflicts.blockers(self.cfg, self.launcher_states(), process))
        except Exception as e:
            # an invalid config (unknown dependency, cycle) blocks nothing
            # here: starting reports it
            logger.debug(f'blockers of {process}: {e}')
            return []


    def blocked_by_entries(self, blockers):
        return [{'resource': b['resource'],
                 'holder': b['holder'],
                 'holder_status': self.status_cache.get(b['holder'], 'unknown'),
                 'via': b['via']} for b in blockers]


    async def start(self, process, user_params={}, user_variants=[], force=False):
        
        async def on_launcher_event(proc, text):

            msg = {
                'type': 'proc',
                'content': 'output',
                'name': 'launcher',
                'stdout': f'[{proc}] {text}',
                'stderr': '',
            }

            pbmsg = generic_pb2.Message()
            pbmsg.process_output.name = 'launcher'
            pbmsg.process_output.out = f'[{proc}] {text}'
            await self.srv.ws_send_to_all(pbmsg)
        
        launcher = ConcertLauncher(self.cfg, connection_manager=default_connection_manager)
        options = dict(params=user_params, variants=user_variants, notify_event=on_launcher_event)
        if conflicts is not None:
            options['force'] = force
        return await launcher.execute_process(process, **options)
    
    async def kill(self, process, graceful=True):

        async def on_launcher_event(proc, text):
            pbmsg = generic_pb2.Message()
            pbmsg.process_output.name = 'launcher'
            pbmsg.process_output.out = f'[{proc}] {text}'
            await self.srv.ws_send_to_all(pbmsg)

        return await exe.kill(process=process, 
                              cfg=self.cfg, 
                              graceful=graceful,
                              notify_event=on_launcher_event)
        
    

    
