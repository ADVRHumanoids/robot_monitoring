"""Health checks, lab commands and end-to-end verification inside the GUI image."""
import argparse
import asyncio
import json
import math
import socket
import time

import aiohttp
from xbot2_gui_server.proto import generic_pb2

BASE = 'http://127.0.0.1:8080'

async def request(session, method, path, **kwargs):
    async with session.request(method, BASE + path, **kwargs) as response:
        data = await response.json(content_type=None)
        if response.status >= 400 or (isinstance(data, dict) and data.get('success') is False):
            raise RuntimeError(f'{method} {path}: {response.status} {data}')
        return data

async def fault(enabled, perception=False):
    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import SetBool
    rclpy.init()
    node = Node('mock_fault_control')
    try:
        client = node.create_client(SetBool, '/mock/perception_fault' if perception else '/mock/inject_fault')
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError('mock fault service unavailable')
        future = client.call_async(SetBool.Request(data=enabled))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        if not future.done() or not future.result().success:
            raise RuntimeError('mock fault command failed')
        print(f'fault={enabled} perception={perception}')
    finally:
        node.destroy_node()
        rclpy.shutdown()

async def verify(session):
    processes = await request(session, 'GET', '/process/get_list')
    running = {p['name'] for p in processes if p['status'] == 'Running'}
    assert {'robot', 'sensors', 'planner', 'logger'} <= running, processes
    assert {p['machine'] for p in processes} == {'mock@robot', 'mock@perception'}
    info = await request(session, 'GET', '/joint_states/info')
    assert len(info['jnames']) == 6 and len(info['qmin']) == 6
    plugins = (await request(session, 'GET', '/plugin/get_list'))['plugins']
    assert 'ros_control' in plugins
    await request(session, 'PUT', '/plugin/homing/command/start')
    await request(session, 'PUT', '/plugin/homing/command/stop')
    await request(session, 'POST', '/joint/safety/set_filter_active?active=false')
    await request(session, 'POST', '/joint/safety/set_filter_active?active=true')
    await request(session, 'POST', '/joint/safety/set_filter_profile?profile=smooth')
    await request(session, 'POST', '/joint/safety/set_enabled?enabled=true')
    await request(session, 'POST', '/joint_command/motor_ctrl/joint_1?ctrl=start')
    await request(session, 'POST', '/joint_command/brake_ctrl/joint_1?ctrl=release')
    original = await request(session, 'GET', '/parameters/info')
    await request(session, 'POST', '/parameters/set_value', json={'mock/amplitude': 0.4})
    changed = await request(session, 'GET', '/parameters/info')
    assert json.loads(changed['value'][changed['name'].index('mock/amplitude')]) == 0.4
    await request(session, 'POST', '/parameters/set_value', json=dict(zip(original['name'], map(json.loads, original['value']))))
    await request(session, 'PUT', '/joint_command/goto/joint_1?qref=0.6&time=0.3')
    await asyncio.sleep(0.4)
    info = await request(session, 'GET', '/joint_states/info')
    assert math.isclose(info['jstate']['linkPos'][0], 0.6, abs_tol=0.03), info
    seen = set()
    outputs = set()
    async with session.ws_connect(BASE + '/ws') as ws:
        await ws.send_json({'type': 'request_ws_udp_tunnel'})
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            frame = await ws.receive(timeout=5)
            if frame.type != aiohttp.WSMsgType.BINARY:
                continue
            msg = generic_pb2.Message.FromString(frame.data)
            if msg.HasField('jointstate'):
                assert len(msg.jointstate.linkPos) == 6
                seen.add('joints')
            if msg.HasField('process_output') and 'MOCK' in msg.process_output.out:
                outputs.add(msg.process_output.name)
            if msg.HasField('text'):
                payload = json.loads(msg.text.text)
                seen.add(payload.get('type'))
            if {'joints', 'plugin_stats', 'diagnostics', 'proc_status', 'joint_device_info'} <= seen and {'robot', 'sensors', 'planner', 'logger'} <= outputs:
                break
    assert {'joints', 'plugin_stats', 'diagnostics', 'proc_status', 'joint_device_info'} <= seen, seen
    assert {'robot', 'sensors', 'planner', 'logger'} <= outputs, outputs
    await fault(True)
    async with session.ws_connect(BASE + '/ws') as ws:
        deadline = time.monotonic() + 8
        found = False
        try:
            while time.monotonic() < deadline:
                frame = await ws.receive(timeout=4)
                if frame.type == aiohttp.WSMsgType.BINARY:
                    msg = generic_pb2.Message.FromString(frame.data)
                    if msg.HasField('text'):
                        data = json.loads(msg.text.text)
                        if data.get('type') == 'diagnostics' and any(s['level'] == 2 for s in data['status']):
                            found = True
                            break
            assert found, 'injected fault did not reach GUI diagnostics'
        finally:
            await fault(False)
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.setblocking(False)
    try:
        loop = asyncio.get_running_loop()
        await loop.sock_sendto(udp, b'udp_discovery', ('127.0.0.1', 8080))
        packet, _ = await asyncio.wait_for(loop.sock_recvfrom(udp, 65535), 5)
        assert generic_pb2.Message.FromString(packet).ByteSize() > 0
    finally:
        udp.close()
    await request(session, 'PUT', '/process/logger/command/stop')
    await request(session, 'PUT', '/process/logger/command/start')
    async with session.get(BASE + '/monitor/') as response:
        assert response.status == 200 and '<html' in await response.text()
    print('PASS: two SSH machines, four running tmux processes, ROS joint commands, plugin and safety services, parameters, protobuf telemetry, stdout, diagnostics/fault recovery, process stop/start and web monitor')

async def wait_machine_state(session, outage):
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        data = await request(session, 'GET', '/process/get_list')
        states = {p['name']: p['status'] for p in data}
        robot_state = 'unknown' if outage else 'Running'
        if (states.get('robot') == robot_state and states.get('logger') == robot_state
                and states.get('sensors') == 'Running' and states.get('planner') == 'Running'):
            if not outage:
                try:
                    await request(session, 'GET', '/mock/health')
                except RuntimeError:
                    await asyncio.sleep(0.5)
                    continue
            print('PASS: remote host unavailable; other host remains running' if outage
                  else 'PASS: remote status and fresh ROS telemetry recovered')
            return
        await asyncio.sleep(0.5)
    raise AssertionError(f'machine state did not converge: {states}')


async def main(args):
    if args.action == 'fault':
        return await fault(args.value == 'on', args.perception)
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=60)) as session:
        if args.action == 'health':
            result = await request(session, 'GET', '/mock/health')
            assert result['ready']
        elif args.action in ('wait-outage', 'wait-recovery'):
            await wait_machine_state(session, args.action == 'wait-outage')
        elif args.action == 'verify':
            await verify(session)
        elif args.action == 'status':
            print(json.dumps(await request(session, 'GET', '/process/get_list'), indent=2))
        elif args.action == 'command':
            print(await request(session, 'PUT', f'/process/{args.process}/command/{args.command}'))
        elif args.action == 'seed':
            data = await request(session, 'GET', '/process/get_list')
            for process in data:
                if process['name'] in {'robot', 'sensors', 'planner', 'logger'} and process['status'] != 'Running':
                    await request(session, 'PUT', f'/process/{process["name"]}/command/start')

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['health', 'verify', 'status', 'command', 'fault', 'seed', 'wait-outage', 'wait-recovery'])
    parser.add_argument('value', nargs='?', choices=['on', 'off'])
    parser.add_argument('--perception', action='store_true')
    parser.add_argument('--process')
    parser.add_argument('--command', choices=['start', 'stop', 'kill'])
    asyncio.run(main(parser.parse_args()))
