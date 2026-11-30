"""Transport compatibility test without starting ROS or an HTTP listener."""

import asyncio
import sys
from pathlib import Path


SERVER_SRC = Path(__file__).parents[1] / "src"
PROTO_SRC = SERVER_SRC / "xbot2_gui_server" / "proto"
sys.path[:0] = [str(SERVER_SRC), str(PROTO_SRC)]

from xbot2_gui_server.server import Xbot2WebServer  # noqa: E402


class FakeWebSocket:
    def __init__(self):
        self.messages = []

    async def send_bytes(self, message):
        self.messages.append(message)


class FakeUdpSocket:
    def __init__(self):
        self.messages = []

    def sendto(self, message, address):
        self.messages.append((message, address))


def test_udp_broadcast_is_mirrored_only_to_opted_in_websockets():
    server = Xbot2WebServer.__new__(Xbot2WebServer)
    tunnel_client = FakeWebSocket()
    regular_client = FakeWebSocket()
    udp_client = ("127.0.0.1", 9000)

    server.ws_clients = {tunnel_client, regular_client}
    server.ws_udp_tunnel = {tunnel_client}
    server.udp = FakeUdpSocket()
    server.udp_clients = {udp_client}
    server.udp_msg_seq = 0

    asyncio.run(server.udp_send_to_all({"type": "proc_status", "name": "core"}))

    assert len(tunnel_client.messages) == 1
    assert regular_client.messages == []
    assert len(server.udp.messages) == 1
    assert server.udp.messages[0][1] == udp_client


def test_stalled_and_disconnected_clients_do_not_block_healthy_client():
    async def scenario():
        server = Xbot2WebServer.__new__(Xbot2WebServer)
        server.ws_send_timeout = 0.05
        healthy = FakeWebSocket()
        class Stalled:
            async def send_bytes(self, message):
                await asyncio.Event().wait()
            async def close(self):
                pass
        class Disconnected(Stalled):
            async def send_bytes(self, message):
                raise ConnectionResetError
        slow, broken = Stalled(), Disconnected()
        server.ws_clients = {healthy, slow, broken}
        server.ws_udp_tunnel = {healthy, slow, broken}
        task = asyncio.create_task(server.ws_send_to_all('test'))
        await asyncio.sleep(0.01)
        assert len(healthy.messages) == 1
        assert not task.done()
        expired = await asyncio.wait_for(task, 0.2)
        assert expired == {slow, broken}
        assert server.ws_clients == server.ws_udp_tunnel == {healthy}
    asyncio.run(scenario())


def test_websocket_fanout_propagates_cancellation():
    async def scenario():
        server = Xbot2WebServer.__new__(Xbot2WebServer)
        entered = asyncio.Event()
        class Stalled:
            async def send_bytes(self, message):
                entered.set()
                await asyncio.Event().wait()
        server.ws_clients = {Stalled()}
        server.ws_udp_tunnel = set()
        task = asyncio.create_task(server.ws_send_to_all('test'))
        await entered.wait()
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        else:
            raise AssertionError('cancellation swallowed')
    asyncio.run(scenario())
