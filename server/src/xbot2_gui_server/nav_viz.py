import logging
"""Navigation visualization: height map, plans and robot pose, on demand.

Heavy data goes only to the websocket clients that asked for it:

    {"type": "nav_viz_subscribe", "streams": ["heightmap", "local_plan"]}
    {"type": "nav_viz_unsubscribe", "streams": [...]}   # no "streams": all of them

Subscribe again with heightmap_quality set to full, balanced or low_bandwidth
to change the grid-map encoding. The default is balanced.

A stream's ROS subscription (and the TF listener) exists only while some client
is subscribed to it. Each stream sends its latest data at most at its rate; a
client still busy receiving the previous message skips the new one, so a slow
client neither delays the others nor queues stale data.

ROS runs on a node of its own, spun by a thread of its own, so the server's
node (busy with ~1 kHz joint states) cannot starve these subscriptions. Frames come
from a light TF cache (_LightTf): /tf_static, and only the /tf messages that mention
one of tf_frames (default: map, odom and fixed_frame), filtered before deserializing.
The robot's own /tf (~1 kHz from xbot2) is never deserialized: a full Python TF
listener costs a CPU core there. So the poses served are those of tf_frames'
children (odom -> pelvis from the localization), and a plan's frame must connect to
fixed_frame through those edges.

Everything is expressed in fixed_frame (default odom). Config (server yaml):

    nav_viz:
      fixed_frame: odom
      streams:
        heightmap: {type: grid_map, topic: ..., layer: elevation, size: 4.0, resolution: 0.0, rate: 5.0}
        local_plan: {type: path, topic: ..., rate: 10.0}
        global_plan: {type: path, topic: ..., rate: 2.0}
        base_pose: {type: pose, rate: 20.0}   # child_frame: the URDF root by default
        base_velocity: {type: velocity, cmd_topic: ..., meas_topic: ..., rate: 20.0,
                        filter_tau: 0.2, twist_in_parent: false}
      tf_frames: [map, odom]
"""

import asyncio
import copy
import json
import math
import zlib

import numpy as np
from aiohttp import web

from . import ros_utils
from . import utils
from .server import ServerBase
from .proto import generic_pb2, nav_viz_pb2

logger = logging.getLogger(__name__)

ros_handle: ros_utils.RosWrapper = ros_utils.ros_handle


DEFAULT_CONFIG = {
    'fixed_frame': 'odom',
    'tf_frames': ['map', 'odom'],
    'streams': {
        'heightmap': {
            'type': 'grid_map',
            'topic': '/perception/elevation_mapping_node/elevation_map',
            'layer': 'elevation',
            'size': 4.0,          # m, square around the robot; 0: whole map
            'resolution': 0.0,    # m, coarser than the map's: block averages; 0: map's
            'rate': 5.0,
        },
        'local_plan': {
            'type': 'path',
            'topic': '/planner/local/optimal_trajectory',
            'rate': 10.0,
        },
        'global_plan': {
            'type': 'path',
            'topic': '/planner/global/plan',
            'rate': 2.0,
        },
        'base_pose': {
            'type': 'pose',
            'child_frame': '',
            'rate': 20.0,
        },
        'base_velocity': {
            'type': 'velocity',
            # what the locomotion policy receives (after nav_stop)
            'cmd_topic': '/policy_deploy_node/commands/base_velocity',  # geometry_msgs/Twist
            # measured base twist: the localization's odometry (FAST-LIO, ~10 Hz) in the
            # pelvis frame, as the nav controller sees it (in sim, /pelvis/odom is ground truth)
            'meas_topic': '/localization/fast_lio_odom_bridge/odometry', # nav_msgs/Odometry
            'twist_in_parent': False,  # True: odometry twist in header frame, not child frame
            'filter_tau': 0.2,         # s, low-pass on the measured twist (gait oscillation)
            'rate': 20.0,
        },
    },
}


def _stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def _quat_to_rot(q):
    """quaternion x y z w -> 3x3 rotation matrix"""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _block_average(z, k):
    ny, nx = z.shape[0] // k, z.shape[1] // k
    blocks = z[:ny * k, :nx * k].reshape(ny, k, nx, k)
    valid = np.isfinite(blocks)
    n = valid.sum(axis=(1, 3))
    sums = np.where(valid, blocks, 0).sum(axis=(1, 3))
    return np.divide(sums, n, out=np.full((ny, nx), np.nan, dtype=np.float32), where=n > 0)


def grid_map_to_pb(msg, layer: str, name: str, center=None, size=0.0,
                   resolution=0.0) -> generic_pb2.Message:
    """grid_map_msgs/GridMap layer -> NavGridMap, cells x fastest in ascending x and y.

    size > 0: only the cells whose centers lie in the size x size square (axis aligned)
    around center (x, y, in the map's frame; default the map's center).
    resolution > 0: cells averaged (ignoring cells without data) in blocks of
    round(resolution / map resolution) cells per side.

    grid_map stores each layer column major (outer dimension: columns), as a circular
    buffer starting at (outer_start_index, inner_start_index) = (row, column) start, as
    written by grid_map_ros. Row index grows towards -x, column index towards -y.
    """
    if layer not in msg.layers:
        raise KeyError(f'layer "{layer}" not in {list(msg.layers)}')
    data = msg.data[msg.layers.index(layer)]
    dims = {d.label: d.size for d in data.layout.dim}
    ncols = dims.get('column_index', data.layout.dim[0].size)
    nrows = dims.get('row_index', data.layout.dim[1].size)
    m = np.asarray(data.data, dtype=np.float32).reshape(ncols, nrows)  # m[col, row]
    m = np.roll(m, (-msg.inner_start_index, -msg.outer_start_index), axis=(0, 1))
    z = m[::-1, ::-1]  # z[iy, ix], ascending y and x

    # the map's pose: its center, rotation assumed to be identity (as elevation mapping)
    res = msg.info.resolution
    cx, cy, cz = msg.info.pose.position.x, msg.info.pose.position.y, msg.info.pose.position.z

    x0 = cx - nrows * res / 2 + res / 2
    y0 = cy - ncols * res / 2 + res / 2

    # crop around center
    if size > 0:
        px, py = center if center is not None else (cx, cy)
        ix_lo = max(0, int(math.ceil((px - size / 2 - x0) / res - 1e-6)))
        ix_hi = min(z.shape[1], int(math.floor((px + size / 2 - x0) / res + 1e-6)) + 1)
        iy_lo = max(0, int(math.ceil((py - size / 2 - y0) / res - 1e-6)))
        iy_hi = min(z.shape[0], int(math.floor((py + size / 2 - y0) / res + 1e-6)) + 1)
        z = z[iy_lo:max(iy_lo, iy_hi), ix_lo:max(ix_lo, ix_hi)]
        x0 += ix_lo * res
        y0 += iy_lo * res

    # downsample
    k = max(1, int(round(resolution / res))) if resolution > 0 else 1
    if k > 1:
        z = _block_average(z, k)
        x0 += (k - 1) * res / 2
        y0 += (k - 1) * res / 2
        res *= k

    valid = np.isfinite(z)
    q = np.full(z.shape, 0xFFFF, dtype='<u2')
    if valid.any():
        zmin = float(z[valid].min())
        zmax = float(z[valid].max())
    else:
        zmin = zmax = 0.0
    scale = max((zmax - zmin) / 65534.0, 1e-6)
    q[valid] = np.rint((z[valid] - zmin) / scale).astype('<u2')

    pb = generic_pb2.Message()
    g = pb.nav_grid_map
    g.name = name
    g.frame = msg.header.frame_id
    g.stamp = _stamp_to_sec(msg.header.stamp)
    g.resolution = res
    g.x0 = x0
    g.y0 = y0
    g.nx = z.shape[1]
    g.ny = z.shape[0]
    g.z_min = zmin + cz
    g.z_scale = scale
    g.z = q.tobytes()
    return pb


def _encode_grid_map(pb, quality):
    encoded = generic_pb2.Message()
    encoded.CopyFrom(pb)
    grid = encoded.nav_grid_map
    grid.encoding = nav_viz_pb2.NavGridMap.ZLIB_U16

    if quality != 'full':
        raw = np.frombuffer(grid.z, dtype='<u2').reshape(grid.ny, grid.nx)
        cells = np.where(raw == 0xFFFF, np.nan, raw)
        coarse = quality == 'low_bandwidth' and min(grid.nx, grid.ny) >= 2
        if coarse:
            cells = _block_average(cells, 2)
            grid.ny, grid.nx = cells.shape
            grid.x0 += grid.resolution / 2
            grid.y0 += grid.resolution / 2
            grid.resolution *= 2

        valid = np.isfinite(cells)
        heights = cells[valid]
        lo = float(heights.min()) if heights.size else 0.0
        hi = float(heights.max()) if heights.size else lo
        step = max((hi - lo) / 254, 1e-6 / grid.z_scale)
        # Include the rounding from the original uint16 encoding in the error budget.
        if not heights.size or (step + 1) * grid.z_scale / 2 <= 0.01:
            q = np.full(cells.shape, 0xFF, dtype=np.uint8)
            q[valid] = np.rint((heights - lo) / step).astype(np.uint8)
            grid.z_min += lo * grid.z_scale
            grid.z_scale *= step
            grid.encoding = nav_viz_pb2.NavGridMap.ZLIB_U8
            grid.z = q.tobytes()
        elif coarse:
            grid.z = np.where(valid, np.rint(cells), 0xFFFF).astype('<u2').tobytes()

    grid.z = zlib.compress(grid.z, level=1)
    return encoded.SerializeToString()


class _LightTf:
    """Latest transforms of the TF edges that mention one of `frames`, composed on request.

    /tf (~1 kHz from xbot2) is not handed to the executor, whose per-message callback
    overhead alone costs a third of a core: its subscription lives on a node that is not
    spun, and a 50 Hz timer drains its queue, serialized, deserializing only the
    messages whose bytes contain one of the frame names. /tf_static is always
    deserialized (latched, rare).
    """

    def __init__(self, node, frames):
        import rclpy
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from tf2_msgs.msg import TFMessage
        self.keys = [f.encode() for f in frames if f]
        self.edges = dict()  # child -> (parent, R, t, stamp)
        self._TFMessage = TFMessage
        # not spun: its queue holds 0.5 s of 1 kHz /tf between two drains
        self.raw_node = rclpy.create_node('xbot2_gui_server_nav_viz_tf')
        self.raw_sub = self.raw_node.create_subscription(TFMessage, '/tf', lambda _: None,
                                                         QoSProfile(depth=500), raw=True)
        self.subs = [
            node.create_subscription(TFMessage, '/tf_static', self._on_tf,
                                     QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                reliability=ReliabilityPolicy.RELIABLE)),
        ]
        self.timer = node.create_timer(0.02, self._drain)

    def _drain(self):
        from rclpy.serialization import deserialize_message
        sub = self.raw_sub
        with sub.handle:
            for _ in range(2000):
                res = sub.handle.take_message(sub.msg_type, True)
                if res is None:
                    break
                data = res[0]
                if any(k in data for k in self.keys):
                    self._on_tf(deserialize_message(data, self._TFMessage))

    def _on_tf(self, msg):
        for tf in msg.transforms:
            t = tf.transform.translation
            r = tf.transform.rotation
            self.edges[tf.child_frame_id] = (tf.header.frame_id,
                                             _quat_to_rot((r.x, r.y, r.z, r.w)),
                                             np.array([t.x, t.y, t.z]),
                                             _stamp_to_sec(tf.header.stamp))

    def _to_root(self, frame):
        """(root, R, t, stamp) with p_root = R p_frame + t; stamp of the newest edge used"""
        R, t, stamp = np.eye(3), np.zeros(3), 0.0
        seen = set()
        while frame in self.edges and frame not in seen:
            seen.add(frame)
            parent, Rp, tp, st = self.edges[frame]
            R, t = Rp @ R, Rp @ t + tp
            stamp = max(stamp, st)
            frame = parent
        return frame, R, t, stamp

    def lookup(self, target, source):
        """(R, t, stamp) with p_target = R p_source + t"""
        if target == source:
            return np.eye(3), np.zeros(3), 0.0
        rs, Rs, ts, ss = self._to_root(source)
        rt, Rt, tt, st = self._to_root(target)
        if rs != rt:
            raise LookupError(f'no transform {target} <- {source} through edges of '
                              f'{[k.decode() for k in self.keys]}')
        return Rt.T @ Rs, Rt.T @ (ts - tt), max(ss, st)

    def destroy(self, node):
        node.destroy_timer(self.timer)
        for sub in self.subs:
            node.destroy_subscription(sub)
        self.subs = []
        self.raw_node.destroy_node()


class _Stream:

    def __init__(self, name, cfg):
        self.name = name
        self.cfg = cfg
        self.type = cfg['type']
        self.period = 1.0 / float(cfg.get('rate', 5.0))
        self.clients = {}       # websocket -> optional grid-map quality
        self.busy = set()        # websockets still sending this stream's previous msg
        self.sub = None
        self.latest = None       # latest ros msg, None once consumed
        self.extra = dict()      # per-type state (velocity: raw odometry queue, filter)
        self.task: asyncio.Task = None
        self.errors = None       # utils.ThrottledLog, while running


class NavVizHandler:

    def __init__(self, srv: ServerBase, config=dict()) -> None:

        self.srv = srv
        self.cfg = copy.deepcopy(DEFAULT_CONFIG)
        self.cfg['fixed_frame'] = config.get('fixed_frame', self.cfg['fixed_frame'])
        for name, scfg in config.get('streams', {}).items():
            self.cfg['streams'][name] = {**self.cfg['streams'].get(name, {}), **scfg}
        self.fixed_frame = self.cfg['fixed_frame']

        self.streams = {name: _Stream(name, scfg) for name, scfg in self.cfg['streams'].items()}

        frames = list(self.cfg.get('tf_frames', [])) + [self.fixed_frame]
        self.tf_frames = list(dict.fromkeys(config.get('tf_frames', frames) + [self.fixed_frame]))

        # ros node, its spinning thread and tf cache (created on demand)
        self.node = None
        self.executor = None
        self.spin_thread = None
        self.tf = None

        self.srv.register_ws_coroutine(self.handle_ws_msg)
        self.srv.add_route('GET', '/nav_viz/info', self.info_handler, 'nav_viz_info')

    # --- client requests

    @utils.handle_exceptions
    async def info_handler(self, request):
        return web.Response(text=json.dumps({
            'success': True,
            'message': 'ok',
            'fixed_frame': self.fixed_frame,
            'streams': {n: {'type': s.type, 'rate': 1.0 / s.period, 'topic': s.cfg.get('topic', '')}
                        for n, s in self.streams.items()},
        }))

    async def handle_ws_msg(self, msg, proto, sock):

        op = msg.get('type')
        if op not in ('nav_viz_subscribe', 'nav_viz_unsubscribe'):
            return

        if proto != 'ws':
            # heavy messages do not fit udp datagrams
            await self.srv.log('nav_viz: subscriptions are accepted over websocket only', 1)
            return

        names = msg.get('streams') or list(self.streams.keys())
        quality = msg.get('heightmap_quality')
        if quality not in ('full', 'balanced', 'low_bandwidth'):
            quality = 'balanced'

        for name in names:
            stream = self.streams.get(name)
            if stream is None:
                await self.srv.log(f'nav_viz: unknown stream "{name}"', 1)
                continue
            if op == 'nav_viz_subscribe':
                stream.clients[sock] = quality if stream.type == 'grid_map' else None
                self._start(stream)
            else:
                stream.clients.pop(sock, None)

        logger.debug(f'nav_viz: {op} {names}; clients per stream: ' +
              ', '.join(f'{n}={len(s.clients)}' for n, s in self.streams.items()))

    # --- stream lifecycle

    def _start(self, stream: _Stream):
        if stream.task is None or stream.task.done():
            stream.task = self.srv.schedule_task(self._run(stream))

    async def _run(self, stream: _Stream):

        logger.debug(f'nav_viz: stream {stream.name} started')
        stream.errors = utils.ThrottledLog(logger, f'nav_viz: stream {stream.name}')

        try:
            self._open(stream)
            while True:
                # drop closed sockets; stop when nobody listens
                stream.clients = {ws: quality for ws, quality in stream.clients.items() if not ws.closed}
                if not stream.clients:
                    break
                try:
                    pb = self._build(stream)
                    if pb is not None:
                        self._send(stream, pb)
                    stream.errors.ok()
                except Exception as e:
                    stream.errors.error(e)
                await asyncio.sleep(stream.period)
        finally:
            self._close(stream)
            logger.debug(f'nav_viz: stream {stream.name} stopped')

    def _open(self, stream: _Stream):

        self._node_acquire()
        stream.latest = None

        def on_msg(msg):
            # runs on the spinning thread: only store the latest msg
            stream.latest = msg

        if stream.type == 'grid_map':
            from grid_map_msgs.msg import GridMap
            stream.sub = self.node.create_subscription(GridMap, stream.cfg['topic'], on_msg, 1)
        elif stream.type == 'path':
            from nav_msgs.msg import Path
            stream.sub = self.node.create_subscription(Path, stream.cfg['topic'], on_msg, 1)
        elif stream.type == 'velocity':
            self._open_velocity(stream)

    def _open_velocity(self, stream: _Stream):
        import time
        import rclpy
        from rclpy.qos import QoSProfile
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry

        x = stream.extra = {'cmd': None, 'cmd_time': None, 'meas': None, 'meas_stamp': 0.0,
                            'meas_time': None,
                            'Odometry': Odometry, 'time': time.monotonic}

        def on_cmd(msg):
            x['cmd'] = (msg.linear.x, msg.linear.y, msg.angular.z)
            x['cmd_time'] = time.monotonic()

        stream.sub = self.node.create_subscription(Twist, stream.cfg['cmd_topic'], on_cmd, 10)

        # odometry can come at ~1 kHz (simulator): like /tf, keep it out of the executor;
        # a node that is not spun queues it serialized, _build_velocity drains it
        x['raw_node'] = rclpy.create_node(f'xbot2_gui_server_nav_viz_{stream.name}')
        x['raw_sub'] = x['raw_node'].create_subscription(Odometry, stream.cfg['meas_topic'],
                                                         lambda _: None, QoSProfile(depth=200),
                                                         raw=True)

    def _close(self, stream: _Stream):
        if stream.sub is not None:
            self.node.destroy_subscription(stream.sub)
            stream.sub = None
        if 'raw_node' in stream.extra:
            stream.extra['raw_node'].destroy_node()
        stream.extra = dict()
        stream.latest = None
        stream.busy.clear()
        if not any(s.task is not None and not s.task.done() and s is not stream
                   for s in self.streams.values()):
            self._node_release()

    # --- ros node

    def _node_acquire(self):
        if self.node is not None:
            return
        import threading
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        self.node = rclpy.create_node('xbot2_gui_server_nav_viz')
        self.tf = _LightTf(self.node, self.tf_frames)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.spin_thread = threading.Thread(target=self._spin, args=(self.executor,), daemon=True)
        self.spin_thread.start()
        print(f'nav_viz: node started (tf frames {self.tf_frames})')

    @staticmethod
    def _spin(executor):
        # an exception in a callback escapes spin(): log it and keep spinning, until
        # the executor is shut down (by _node_release) or ros is
        import rclpy
        errors = utils.ThrottledErrors(logger, 'nav_viz: ros callback')
        while True:
            try:
                executor.spin()
                return
            except Exception as e:
                if getattr(executor, '_is_shutdown', False) or not rclpy.ok():
                    logger.debug(f'nav_viz: spin thread exiting: {e}')
                    return
                errors.error(e)

    def _node_release(self):
        if self.node is None:
            return
        self.executor.shutdown(timeout_sec=1.0)
        self.spin_thread.join(timeout=1.0)
        self.tf.destroy(self.node)
        self.node.destroy_node()
        self.node = self.executor = self.spin_thread = self.tf = None
        print('nav_viz: node stopped')

    def _lookup(self, source_frame):
        """latest transform fixed_frame <- source_frame as (R, t, stamp)"""
        return self.tf.lookup(self.fixed_frame, source_frame)

    # --- messages

    def _build(self, stream: _Stream):

        if stream.type == 'pose':
            return self._build_pose(stream)

        if stream.type == 'velocity':
            return self._build_velocity(stream)

        msg = stream.latest
        if msg is None:
            return None
        stream.latest = None

        if stream.type == 'grid_map':
            center = None
            try:
                _, t, _ = self.tf.lookup(msg.header.frame_id, self._urdf_root() or 'base_link')
                center = (t[0], t[1])
            except LookupError:
                pass  # around the map's center (elevation mapping: around the robot)
            pb = grid_map_to_pb(msg, stream.cfg.get('layer', 'elevation'), stream.name,
                                center=center,
                                size=float(stream.cfg.get('size', 0.0)),
                                resolution=float(stream.cfg.get('resolution', 0.0)))
            if pb.nav_grid_map.frame != self.fixed_frame:
                raise RuntimeError(f'grid map frame "{pb.nav_grid_map.frame}" is not the fixed '
                                   f'frame "{self.fixed_frame}"')
            return pb

        if stream.type == 'path':
            xyz = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                            for p in msg.poses], dtype=float).reshape(-1, 3)
            frame = msg.header.frame_id or self.fixed_frame
            if frame != self.fixed_frame and len(xyz):
                R, t, _ = self._lookup(frame)
                xyz = xyz @ R.T + t
            pb = generic_pb2.Message()
            pb.nav_path.name = stream.name
            pb.nav_path.frame = self.fixed_frame
            pb.nav_path.stamp = _stamp_to_sec(msg.header.stamp)
            pb.nav_path.xyz.extend(xyz.astype(np.float32).ravel().tolist())
            return pb

        return None

    def _build_pose(self, stream: _Stream):
        child = stream.cfg.get('child_frame') or self._urdf_root() or 'base_link'
        try:
            R, t, stamp = self._lookup(child)
        except LookupError:
            return None  # not available yet
        if stamp == stream.latest:
            return None  # nothing new
        stream.latest = stamp
        w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
        if w > 1e-6:
            rot = [(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w),
                   (R[1, 0] - R[0, 1]) / (4 * w), w]
        else:
            from scipy.spatial.transform import Rotation
            rot = Rotation.from_matrix(R).as_quat().tolist()
        pb = generic_pb2.Message()
        p = pb.nav_pose
        p.name = stream.name
        p.frame = self.fixed_frame
        p.child_frame = child
        p.stamp = stamp
        p.pos.extend(t.tolist())
        p.rot.extend(rot)
        return pb

    def _build_velocity(self, stream: _Stream, max_decode=8):
        from rclpy.serialization import deserialize_message
        x = stream.extra
        now = x['time']()

        # drain the odometry queue; decode a few evenly spaced messages and average them
        raw = []
        sub = x['raw_sub']
        with sub.handle:
            for _ in range(5000):
                res = sub.handle.take_message(sub.msg_type, True)
                if res is None:
                    break
                raw.append(res[0])

        if raw:
            step = max(1, len(raw) // max_decode)
            picked = raw[::-1][::step][:max_decode]  # newest first
            acc = np.zeros(3)
            stamp = 0.0
            for data in picked:
                m = deserialize_message(data, x['Odometry'])
                lin, ang = m.twist.twist.linear, m.twist.twist.angular
                v, w = np.array([lin.x, lin.y, lin.z]), np.array([ang.x, ang.y, ang.z])
                if stream.cfg.get('twist_in_parent', False):
                    q = m.pose.pose.orientation
                    R = _quat_to_rot((q.x, q.y, q.z, q.w))
                    v, w = R.T @ v, R.T @ w
                acc += (v[0], v[1], w[2])
                stamp = max(stamp, _stamp_to_sec(m.header.stamp))
            sample = acc / len(picked)

            # first order low-pass, time constant filter_tau, over the measurement time
            # (odometry can be slower than the stream: ~10 Hz from lidar odometry)
            tau = float(stream.cfg.get('filter_tau', 0.2))
            dt = stamp - x['meas_stamp']
            if x['meas'] is None or not 0 < dt < 1.0:
                x['meas'] = sample
            else:
                a = 1.0 if tau <= 0 else min(1.0, dt / (tau + dt))
                x['meas'] = x['meas'] + a * (sample - x['meas'])
            x['meas_stamp'] = stamp
            x['meas_time'] = now

        if x['meas'] is None:
            return None  # no odometry yet

        pb = generic_pb2.Message()
        v = pb.nav_velocity
        v.name = stream.name
        v.stamp = x['meas_stamp']
        v.cmd.extend(x['cmd'] if x['cmd'] is not None else (0.0, 0.0, 0.0))
        v.meas.extend(x['meas'].tolist())
        v.cmd_age = now - x['cmd_time'] if x['cmd_time'] is not None else -1.0
        v.meas_age = now - x['meas_time']
        return pb

    def _urdf_root(self):
        if getattr(self, '_root_link', None):
            return self._root_link
        urdf = ros_handle.get_urdf()
        if not urdf:
            return None
        from urdf_parser_py import urdf as urdf_parser
        model = urdf_parser.Robot.from_xml_string(urdf.replace('<texture/>', ''))
        root = model.get_root()
        # skip a fixed world link (floating base robots described with a world link)
        children = model.child_map.get(root, [])
        if root == 'world' and len(children) == 1:
            root = children[0][1]
        self._root_link = root
        return root

    # --- sending

    def _send(self, stream: _Stream, pb):
        payloads = {}
        for ws, quality in stream.clients.items():
            if ws in stream.busy:
                continue  # still sending the previous message: skip this one
            if quality not in payloads:
                payloads[quality] = pb.SerializeToString() if quality is None else _encode_grid_map(pb, quality)
            stream.busy.add(ws)
            self.srv.schedule_task(self._send_one(stream, ws, payloads[quality]))

    async def _send_one(self, stream: _Stream, ws, data: bytes):
        try:
            await ws.send_bytes(data)
        except (ConnectionResetError, RuntimeError):
            stream.clients.pop(ws, None)
        except Exception as e:
            logger.exception(f'nav_viz: {stream.name}: send error {type(e).__name__}: {e}')
        finally:
            stream.busy.discard(ws)
