"""Fail-fast lab composition of the production server and its ROS 2 handlers."""
import asyncio
import importlib
import os
from pathlib import Path

from aiohttp import web
import rclpy
import yaml
from concert_launcher import Launcher as ProcessLauncher
from concert_launcher.errors import ResourceConflictError
from xbot2_gui_server import ros_utils
from xbot2_gui_server.server import Xbot2WebServer
from settings import NUM_JOINTS

PORT = int(os.environ.get('MOCK_PORT', '18080'))

class LabServer(Xbot2WebServer):
    def __init__(self):
        self.background_tasks = []
        super().__init__()

    def schedule_task(self, coroutine):
        task = super().schedule_task(coroutine)
        self.background_tasks.append(task)
        return task


async def main():
    ros_utils.ros_handle = ros_utils.RosWrapper()
    srv = LabServer()
    srv.cfgpath = '/opt/mock/server.yaml'
    srv.port = PORT
    cfg = yaml.safe_load(Path(srv.cfgpath).read_text())
    # Handlers import the initialized ROS handle at module load time.
    extensions = {}
    for module, cls in [('joint_states', 'JointStateHandler'), ('joint_device', 'JointDeviceHandler'),
                        ('plugin', 'PluginHandler'), ('launcher', 'Launcher'),
                        ('parameters', 'ParameterHandler'), ('diagnostics', 'DiagnosticsHandler'),
                        ('joint_faults', 'JointFaultHandler'),
                        ('visual', 'VisualHandler'), ('cartesian', 'CartesianHandler'),
                        ('server_stats', 'ServerStatisticsHandler')]:
        handler = getattr(importlib.import_module('xbot2_gui_server.' + module), cls)
        extensions[module] = handler(srv, cfg.get(module, {}))
    srv.extensions = list(extensions.values())
    srv.schedule_task(ros_utils.ros_handle.spin_node())
    srv.schedule_task(srv.heartbeat())
    srv.schedule_task(srv.udp_receiver())

    async def health(request):
        reader = extensions['joint_states'].js
        reader.latest()
        age = None if reader.msg is None else reader.age()
        ready = age is not None and age < 3 and len(reader.msg.name) == NUM_JOINTS
        return web.json_response({'ready': ready, 'mock': True, 'joint_age_seconds': age,
                                  'extensions': list(extensions)}, status=200 if ready else 503)

    async def pages(request):
        return web.json_response({'requested_pages': ['Launcher', 'Monitoring', 'Parameters']})

    async def fault(request):
        # robot fault on (?on=1) or off, as mockctl fault: for GUI tests
        from std_srvs.srv import SetBool
        enabled = request.rel_url.query.get('on', '0') in ('1', 'true')
        client = ros_utils.ros_handle.create_client(SetBool, '/mock/inject_fault')
        res = await ros_utils.ros_handle.call(client, timeout_sec=5.0, data=enabled)
        return web.json_response({'success': res.success, 'fault': enabled})

    srv.add_route('GET', '/mock/health', health, 'mock_health')
    srv.add_route('POST', '/mock/fault', fault, 'mock_fault')
    srv.add_route('GET', '/requested_pages', pages, 'requested_pages')

    async def startup(app):
        config = yaml.safe_load(Path('/opt/mock/launcher.yaml').read_text())
        launcher = ProcessLauncher(config)
        try:
            for process in ('robot', 'sensors', 'planner', 'logger'):
                try:
                    started = await launcher.execute_process(process)
                except ResourceConflictError as e:
                    # e.g. teleop was started instead of planner, and the
                    # server restarted from the GUI: keep that choice
                    print(f'MOCK not starting {process}: {e}', flush=True)
                    continue
                if not started:
                    raise RuntimeError(f'mock process {process} failed to start')
        finally:
            await launcher.close()

    async def cleanup(app):
        pending = srv.background_tasks
        for task in pending:
            task.cancel()
        await asyncio.gather(*pending, return_exceptions=True)
        ros_utils.ros_handle.node.destroy_node()
        ros_utils.ros_handle._reader_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    srv.app.on_startup.append(startup)
    srv.app.on_cleanup.append(cleanup)
    return srv.app


if __name__ == '__main__':
    web.run_app(main(), host='0.0.0.0', port=PORT)
