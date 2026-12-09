"""Transport compatibility test without starting ROS or an HTTP listener."""

import asyncio
import sys
from pathlib import Path
import struct
import zlib

import asyncudp
from aiohttp.test_utils import TestClient, TestServer


SERVER_SRC = Path(__file__).parents[1] / "src"
PROTO_SRC = SERVER_SRC / "xbot2_gui_server" / "proto"
sys.path[:0] = [str(SERVER_SRC), str(PROTO_SRC)]

from xbot2_gui_server.server import Xbot2WebServer  # noqa: E402
from xbot2_gui_server.proto import generic_pb2  # noqa: E402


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
    server.ws_zlib_clients = set()
    server.udp = FakeUdpSocket()
    server.udp_clients = {udp_client}
    server.udp_zlib_clients = set()
    server.udp_msg_seq = 0

    asyncio.run(server.udp_send_to_all({"type": "proc_status", "name": "core"}))

    assert len(tunnel_client.messages) == 1
    assert regular_client.messages == []
    assert len(server.udp.messages) == 1
    assert server.udp.messages[0][1] == udp_client


def test_joint_states_are_compressed_only_for_advertising_clients():
    async def scenario():
        server = Xbot2WebServer()
        server.port = 0
        await server.create_udp_socket()
        receiver = asyncio.create_task(server.udp_receiver())
        raw_udp = await asyncudp.create_socket(local_addr=('127.0.0.1', 0))
        zlib_udp = await asyncudp.create_socket(local_addr=('127.0.0.1', 0))
        try:
            async with TestClient(TestServer(server.app)) as client:
                udp_info = await (await client.get('/udp')).json(content_type=None)
                assert udp_info['protobuf_compression'] == 'zlib'
                server_address = ('127.0.0.1', udp_info['port'])
                async with client.ws_connect('/ws') as raw_ws, client.ws_connect('/ws') as zlib_ws:
                    await raw_ws.send_json({'type': 'request_ws_udp_tunnel'})
                    await zlib_ws.send_json({'type': 'protobuf_capabilities', 'compression': 'zlib'})
                    await zlib_ws.send_json({'type': 'request_ws_udp_tunnel'})
                    raw_udp.sendto(b'udp_discovery', server_address)
                    zlib_udp.sendto(b'udp_discovery_zlib', server_address)

                    async with asyncio.timeout(2):
                        while len(server.ws_udp_tunnel) != 2 or len(server.udp_clients) != 2:
                            await asyncio.sleep(0.01)

                        packet = generic_pb2.Message()
                        packet.jointstate.linkPos.extend([0.25] * 16)
                        await server.udp_send_to_all(packet)

                        for socket, compressed in ((raw_ws, False), (zlib_ws, True)):
                            while True:
                                msg = await socket.receive_bytes()
                                if msg.startswith(b'\x00'):
                                    assert compressed
                                    msg = _unpack_frame(msg)
                                elif compressed:
                                    # The greeting may have been queued before the capability arrived.
                                    assert not generic_pb2.Message.FromString(msg).HasField('jointstate')
                                if generic_pb2.Message.FromString(msg).HasField('jointstate'):
                                    assert msg == packet.SerializeToString()
                                    break

                        raw, _ = await raw_udp.recvfrom()
                        encoded, _ = await zlib_udp.recvfrom()
                        assert raw == packet.SerializeToString()
                        assert _unpack_frame(encoded) == raw
        finally:
            receiver.cancel()
            await asyncio.gather(receiver, return_exceptions=True)
            raw_udp.close()
            zlib_udp.close()
            server.udp.close()

    asyncio.run(scenario())


def _unpack_frame(frame):
    tag, size = struct.unpack_from('!BI', frame)
    assert tag == 0
    payload = zlib.decompress(frame[5:])
    assert size == len(payload)
    return payload
