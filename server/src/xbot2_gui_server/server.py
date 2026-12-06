import asyncio
import aiohttp
import asyncudp
from typing import List
from aiohttp import web
import tempfile
import json
import os
from configparser import ConfigParser
from pathlib import Path
from importlib.metadata import version as package_version
import os
import sys
import psutil
import logging
import time
import ssl 

from . import utils

logger = logging.getLogger(__name__)
from . import mkcert

from xbot2_gui_server.proto import generic_pb2, text_pb2


class ServerBase:

    async def ws_send_to_all(self, msg, clients=None):
        raise NotImplementedError

    async def udp_send_to_all(self, msg, clients=None):
        raise NotImplementedError

    async def msg_send_to_all(self, msg, proto:str, clients=None):
        if proto == 'udp':
            return await self.udp_send_to_all(msg, clients)
        elif proto == 'ws':
            return await self.ws_send_to_all(msg, clients)
        else:
            raise ValueError(f'unsupported protocol "{proto}"')


    def ws_clients(self) -> List[web.WebSocketResponse]:
        raise NotImplementedError

    def register_ws_coroutine(self, coroutine):
        raise NotImplementedError

    def add_route(self, method, path, handler, name):
        raise NotImplementedError

    def schedule_task(self, task) -> asyncio.Task:
        raise NotImplementedError
    
    async def log(self, txt, sev=0):
        raise NotImplementedError


class Xbot2WebServer(ServerBase):

    def __init__(self) -> None:

        self.extensions = []

        # background tasks (see schedule_task)
        self._tasks = set()
        
        # web app
        self.app = web.Application()
        self.port = None

        # event loop
        self.loop = asyncio.get_event_loop()

        # websocket clients
        self.ws_clients = set()
        self.ws_udp_tunnel = set()

        # ws callbacks
        self.ws_callbacks = list()
        self.register_ws_coroutine(self.handle_ping_msg)

        # udp local endpoint
        self.udp : asyncudp.Socket = None
        self.udp_clients = set()  # set of pairs (addr, port)
        self.udp_clients_timeout = dict()
        self.udp_msg_seq = 0

        # add routes
        routes = [
            ('GET', '/', self.root_handler, 'root'),
            ('GET', '/ws', self.websocket_handler, 'websocket'),
            ('GET', '/udp', self.udp_handler, 'udp'),
            ('GET', '/version', self.version_handler, 'version'),
            ('POST', '/restart', self.restart_program, 'restart'),
        ]

        for route in routes:
            self.app.router.add_route(method=route[0], path=route[1], handler=route[2], name=route[3])

        webui_path = os.path.abspath(os.path.dirname(__file__)) + '/webui'
        if os.path.exists(webui_path):
            self.app.add_routes([web.static('/webui', webui_path)])

        # The Vue application is built by ``web/npm run build:server`` directly
        # into this package directory. Keeping the compiled files beside the
        # Python package means Node.js is not needed on the deployed robot.
        monitor_path = os.path.abspath(os.path.dirname(__file__)) + '/monitor'
        if os.path.exists(monitor_path):
            self.monitor_path = monitor_path
            self.app.router.add_get('/monitor', self.monitor_redirect_handler, name='monitor')
            self.app.router.add_get('/monitor/', self.monitor_index_handler, name='monitor_index')
            self.app.add_routes([web.static('/monitor', monitor_path)])

    
    def add_route(self, method, path, handler, name):
        try:
            self.app.router.add_route(method=method, path=path, handler=handler, name=name)
        except ValueError as e:
            pass

    
    def schedule_task(self, task):
        # keep a reference (the loop only keeps weak ones), and report a task that ends
        # with an error at once: nothing else awaits these background tasks
        t = self.loop.create_task(task)
        self._tasks.add(t)
        t.add_done_callback(self._on_task_done)
        return t

    def _on_task_done(self, t: asyncio.Task):
        self._tasks.discard(t)
        if t.cancelled():
            return
        e = t.exception()
        if e is not None:
            logger.critical(f'background task {t.get_coro().__qualname__} died: {type(e).__name__}: {e}',
                            exc_info=e)

    
    def register_ws_coroutine(self, callback):
        self.ws_callbacks.append(callback)

    
    async def ws_send_to_all(self, msg, clients=None):

        if clients is None:
            clients = self.ws_clients
            
        expired_clients = set(ws for ws in clients if ws not in self.ws_clients)
        
        clients = set(clients) & self.ws_clients
            
        if len(clients) == 0:
            return expired_clients

        # wrap with protobuf if needed
        pbmsg = generic_pb2.Message()
        
        if isinstance(msg, generic_pb2.Message):
            pbmsg = msg

        elif isinstance(msg, dict):
            msg = json.dumps(msg)
            pbmsg.text.text = msg

        elif isinstance(msg, str):
            pbmsg = generic_pb2.Message()
            pbmsg.text.text = msg

        # serialize msg to bytes
        msg = pbmsg.SerializeToString()
        
        # print(f'sending ws message size {len(msg)} to {len(clients)} clients')
        
        
        
        # iterate over sockets (one per client)
        for ws in clients:
         
            try:
                await ws.send_bytes(msg)  
            except ConnectionResetError as e:
                pass
            except Exception as e:
                logger.exception(f'ws send failed: {type(e).__name__}: {e}')
                
        return expired_clients


    async def log(self, txt, sev=0):
        
        msg = {
            'type': 'server_log',
            'txt': txt,
            'severity': sev
        }

        print(txt)

        await self.ws_send_to_all(json.dumps(msg))

    
    async def udp_send_to_all(self, msg: str, clients=None):

        # wrap with protobuf if needed
        pbmsg = generic_pb2.Message()
        
        if isinstance(msg, generic_pb2.Message):
            pbmsg = msg

        elif isinstance(msg, dict):
            msg = json.dumps(msg)
            pbmsg.text.text = msg

        elif isinstance(msg, str):
            pbmsg = generic_pb2.Message()
            pbmsg.text.text = msg

        # here we have a protobuf message

        # tunnel udp via ws for wasm clients
        await self.ws_send_to_all(pbmsg, self.ws_udp_tunnel)
        
        # send udp to normal clients
        if self.udp is None:
            return False
        
        # compute expired clients and alive clients
        if clients is None:
            clients = self.udp_clients
            
        expired_clients = set(addr for addr in clients if addr not in self.udp_clients)
        
        clients = set(clients) & self.udp_clients

        if len(clients) == 0:
            return expired_clients
        
        # set sequence number and serialize msg to bytes
        pbmsg.seq = self.udp_msg_seq
        msg = pbmsg.SerializeToString()
        self.udp_msg_seq += 1
        
        for addr in clients:
            self.udp.sendto(msg, addr)

        return expired_clients

    
    def run_server(self, static='.', host='0.0.0.0', port=8080):
        
        # serve static files
        self.resource_dir = tempfile.mkdtemp('xbot2-gui-server')
        self.app.router.add_static('/app', static, show_index=True)

        # # ssl
        # has_certificate, cert_file, cert_key_file = mkcert.generate_mkcert_certificate()
        # if has_certificate:
        #     context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        #     context.load_cert_chain(cert_file.name, cert_key_file.name)
        # else:
        #     context = None

        context = None

        # run
        runner = web.AppRunner(self.app)

        # shorthand        
        loop = self.loop

        # heartbeat
        loop.create_task(self.heartbeat())

        # first execute server start routine
        loop.run_until_complete(self.start_http_server(runner, host, port, None))

        # save port
        self.port = port

        # run udp receiver
        self.schedule_task(self.udp_receiver())

        # then, loop forever
        loop.run_forever()

    
    async def start_http_server(self, runner, host, port, ssl_context):
        await runner.setup()
        print('starting web server')
        site = web.TCPSite(runner, host, port, ssl_context=ssl_context)
        await site.start()
        print('started web server')

      
    # heartbeat broadcaster
    async def heartbeat(self):
        
        """
        broadcast periodic heartbeat with server-relate lightweight data
        note: this also cleans up close websockets and udp clients
        """

        # serialize msg to json
        msg_str = json.dumps(
            {
                'type': 'heartbeat',
            }
        )

        while True:
            
            # save disconnected sockets for later removal
            ws_to_remove = set()
            udp_to_remove = set()

            # check udp timeout
            for addr, timeout in self.udp_clients_timeout.items():
                if time.time() > timeout:
                    print(f'removing stale udp remote {addr}')
                    udp_to_remove.add(addr)

            # iterate over sockets (one per client)
            for ws in self.ws_clients:
                
                try:
                    await ws.send_str(msg_str)  
                except ConnectionResetError as e:
                    print(f'removing stale ws remote')
                    ws_to_remove.add(ws)
                except Exception as e:
                    logger.exception(f'ws heartbeat send failed: {type(e).__name__}: {e}')
            
            for ws in ws_to_remove:
                try:
                    self.ws_clients.remove(ws)
                except KeyError:
                    print('ws already removed')
                
                try:
                    self.ws_udp_tunnel.remove(ws)
                except KeyError:
                    pass

            for addr in udp_to_remove:
                self.udp_clients.remove(addr)
                del self.udp_clients_timeout[addr]
                    

            # periodic loop at 10 Hz
            await asyncio.sleep(0.666)
    

    # root handler serves html for web app
    async def root_handler(self, request):
        raise aiohttp.web.HTTPFound('/monitor/')


    async def monitor_redirect_handler(self, request):
        raise aiohttp.web.HTTPFound('/monitor/')


    async def monitor_index_handler(self, request):
        return aiohttp.web.FileResponse(os.path.join(self.monitor_path, 'index.html'))

   
    # websocket handler
    async def websocket_handler(self, request):
        
        # connect
        ws = web.WebSocketResponse()
        await ws.prepare(request)

        # add new connection
        self.ws_clients.add(ws)
        await self.log(f'new client connected (total is {len(self.ws_clients)})')

        # start receiver task
        await self.websocket_receiver(ws)

        return ws

    
    async def websocket_receiver(self, ws):

        async for msg in ws:
            if msg.type == aiohttp.WSMsgType.TEXT:
                msg = json.loads(msg.data)
                for wcoro in self.ws_callbacks:
                    try:
                        await wcoro(msg, 'ws', ws)
                    except Exception as e:
                        logger.exception(f'{wcoro.__func__.__qualname__} failed on ws message '
                                         f'{msg.get("type")!r}: {type(e).__name__}: {e}')
            elif msg.type == aiohttp.WSMsgType.ERROR:
                logger.error(f'ws connection closed with exception {ws.exception()}')
                break


    async def handle_ping_msg(self, msg, proto, ws):
        
        if msg['type'] == 'ping':
            await self.msg_send_to_all(json.dumps(msg), proto=proto, clients=[ws])
        
        if msg['type'] == 'request_ws_udp_tunnel':
            print(f'set websocket as udp tunnel ({ws})')
            self.ws_udp_tunnel.add(ws)
            

    
    async def create_udp_socket(self):
        port = self.port + 0
        while True:
            try:
                self.udp = await asyncudp.create_socket(local_addr=('0.0.0.0', port))
                print(f'udp socket bound to port {port}')
                return 
            except OSError as e:
                if e.errno == 98:  # address already in use
                    print(f'port {port} already in use, will try a different one')
                    port += 1  # retry
                else:
                    raise RuntimeError('create socket failed: ' + str(e))



    @utils.handle_exceptions
    async def udp_handler(self, req: web.Request):

        addr, port = self.udp.getsockname()

        return web.Response(text=json.dumps(
            {
                'success': True,
                'message': f'server udp port is {port}',
                'port': port
            }
        ))
    

    async def udp_receiver(self):
        
        # bind udp socket
        if self.udp is None:
            await self.create_udp_socket()
            addr, port = self.udp.getsockname()
            await self.log(f'server opened udp endpoint at {addr}:{port}')

        # receiver's infinite loop
        while True:

            try:
                
                # wait till message received
                data, addr = await self.udp.recvfrom()

                # decode to string
                msg = data.decode()

                # update timeout for this client
                self.udp_clients_timeout[addr] = time.time() + 10.0

                # handle udp discovery messages
                if msg == 'udp_discovery' and addr not in self.udp_clients:

                    self.udp_clients.add(addr)

                    await self.log(f'added udp client at {addr}, total is {len(self.udp_clients)}')

                # handle general messages
                if msg != 'udp_discovery':
                    
                    try:
                        msg = json.loads(msg)
                    except Exception as e:
                        logger.error(f'error decoding udp message from {addr}: {e}; msg was {msg[:200]!r}')
                        continue


                    # invoke registered callbacks
                    for wcoro in self.ws_callbacks:
                        try:
                            await wcoro(msg, 'udp', addr)
                        except Exception as e:
                            logger.exception(f'{wcoro.__func__.__qualname__} failed on udp message '
                                             f'{msg.get("type") if isinstance(msg, dict) else ""!r}: {type(e).__name__}: {e}')


            except asyncudp.ClosedError as e:

                logger.warning(f'udp socket closed: {e}')



    @utils.handle_exceptions
    async def version_handler(self, req: web.Request):
        config = ConfigParser()
        src_path = Path(os.path.abspath(__file__)).parent.parent
        root_path = src_path.parent
        cfg_path = os.path.join(root_path, 'setup.cfg')
        config.read(cfg_path)
        try:
            version = f"xbot2-gui-server {config['metadata']['version']}"
        except KeyError:
            version = f"xbot2-gui-server {package_version('xbot2-gui-server')}"

        return web.Response(text=json.dumps(
            {
                'success': True,
                'message': 'got version',
                'version': version
            }
        ))


    @utils.handle_exceptions
    async def restart_program(self, req):
        """
        Restarts the current program, with file objects and descriptors
        cleanup
        """

        try:
            p = psutil.Process(os.getpid())
            for handler in p.open_files() + p.connections():
                os.close(handler.fd)
        except Exception as e:
            logging.error(e)

        python = sys.executable
        os.execl(python, python, *sys.argv)
