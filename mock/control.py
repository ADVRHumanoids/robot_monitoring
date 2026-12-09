"""Health checks, lab commands and end-to-end verification inside the GUI image."""
import argparse
import asyncio
import json
import math
import os
import socket
import time
import xml.etree.ElementTree as ET

import aiohttp
from xbot2_gui_server.proto import generic_pb2
from settings import NUM_JOINTS

PORT = int(os.environ.get('MOCK_PORT', '18080'))
BASE = f'http://127.0.0.1:{PORT}'
PROCESSES = {
    'robot': {'robot', 'logger'},
    'perception': {'sensors', 'planner'},
}


async def messages(ws):
    async for frame in ws:
        if frame.type == aiohttp.WSMsgType.BINARY:
            yield generic_pb2.Message.FromString(frame.data)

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
    names = [f'joint_{i + 1}' for i in range(NUM_JOINTS)]
    assert info['jnames'] == names, info['jnames']
    assert all(len(info[field]) == NUM_JOINTS for field in ('qmin', 'qmax', 'vmax', 'taumax'))
    urdf = (await request(session, 'GET', '/joint_states/urdf'))['urdf']
    assert [joint.attrib['name'] for joint in ET.fromstring(urdf).findall('joint')] == names
    last_joint = names[-1]
    plugins = (await request(session, 'GET', '/plugin/get_list'))['plugins']
    assert 'ros_control' in plugins
    await request(session, 'PUT', '/plugin/homing/command/start')
    await request(session, 'PUT', '/plugin/homing/command/stop')
    await request(session, 'POST', '/joint/safety/set_filter_active?active=false')
    await request(session, 'POST', '/joint/safety/set_filter_active?active=true')
    await request(session, 'POST', '/joint/safety/set_filter_profile?profile=smooth')
    await request(session, 'POST', '/joint/safety/set_enabled?enabled=true')
    await request(session, 'POST', f'/joint_command/motor_ctrl/{last_joint}?ctrl=start')
    await request(session, 'POST', f'/joint_command/brake_ctrl/{last_joint}?ctrl=release')
    original = await request(session, 'GET', '/parameters/info')
    await request(session, 'POST', '/parameters/set_value', json={'mock/amplitude': 0.4})
    changed = await request(session, 'GET', '/parameters/info')
    assert json.loads(changed['value'][changed['name'].index('mock/amplitude')]) == 0.4
    await request(session, 'POST', '/parameters/set_value', json=dict(zip(original['name'], map(json.loads, original['value']))))
    await request(session, 'PUT', f'/joint_command/goto/{last_joint}?qref=0.6&time=0.3')
    await asyncio.sleep(0.4)
    info = await request(session, 'GET', '/joint_states/info')
    assert math.isclose(info['jstate']['linkPos'][-1], 0.6, abs_tol=0.03), info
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
                assert len(msg.jointstate.linkPos) == NUM_JOINTS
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
        discovery = await request(session, 'GET', '/udp')
        assert discovery['port'] == PORT, discovery
        await loop.sock_sendto(udp, b'udp_discovery', ('127.0.0.1', discovery['port']))
        packet, _ = await asyncio.wait_for(loop.sock_recvfrom(udp, 65535), 5)
        assert generic_pb2.Message.FromString(packet).ByteSize() > 0
    finally:
        udp.close()
    await request(session, 'PUT', '/process/logger/command/stop')
    await request(session, 'PUT', '/process/logger/command/start')
    async with session.get(BASE + '/monitor/') as response:
        assert response.status == 200 and '<html' in await response.text()
    print(f'PASS: {NUM_JOINTS} joints in URDF and telemetry, joint commands, two SSH machines, four running tmux processes, plugin and safety services, parameters, protobuf telemetry, stdout, diagnostics/fault recovery, process stop/start and web monitor')

async def wait_machine_state(session, machine, outage):
    affected = PROCESSES[machine]
    expected = {p: 'Running' for processes in PROCESSES.values() for p in processes}
    if outage:
        expected.update(dict.fromkeys(affected, 'unknown'))

    deadline = time.monotonic() + 50
    states, healthy = {}, False
    while time.monotonic() < deadline:
        data = await request(session, 'GET', '/process/get_list')
        states = {p['name']: p['status'] for p in data}
        async with session.get(BASE + '/mock/health') as response:
            healthy = response.status == 200
        if expected.items() <= states.items() and healthy == (not outage or machine != 'robot'):
            break
        await asyncio.sleep(0.5)
    else:
        raise AssertionError(f'{machine} status did not converge: {states}, robot healthy={healthy}')

    if outage:
        print(f'PASS: {machine} unavailable, other host remains running, robot healthy={healthy}')
        return

    outputs = set()
    diagnostics = set()
    async with session.ws_connect(BASE + '/ws') as ws, asyncio.timeout(40):
        async for msg in messages(ws):
            if msg.HasField('process_output') and 'MOCK' in msg.process_output.out:
                outputs.add(msg.process_output.name)
            if msg.HasField('text'):
                data = json.loads(msg.text.text)
                if data.get('type') == 'diagnostics':
                    diagnostics.update(item['name'] for item in data['status'])
            if affected <= outputs and {'Mock/Robot', 'Mock/Perception'} <= diagnostics:
                print(f'PASS: {machine} status, live stdout and ROS telemetry recovered')
                return
    raise AssertionError(f'{machine} recovery stream closed: stdout={outputs}, diagnostics={diagnostics}')


async def main(args):
    if args.action == 'fault':
        return await fault(args.value == 'on', args.perception)
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=60)) as session:
        if args.action == 'health':
            result = await request(session, 'GET', '/mock/health')
            assert result['ready']
        elif args.action in ('wait-outage', 'wait-recovery'):
            await wait_machine_state(session, args.machine, args.action == 'wait-outage')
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
    parser.add_argument('--machine', choices=PROCESSES, default='robot')
    parser.add_argument('--process')
    parser.add_argument('--command', choices=['start', 'stop', 'kill'])
    asyncio.run(main(parser.parse_args()))
