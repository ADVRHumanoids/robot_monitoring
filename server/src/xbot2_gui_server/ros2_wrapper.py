import asyncio
import math
import time
import types

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
import ament_index_python

from std_msgs.msg import String

import logging
from .utils import ThrottledErrors

logger = logging.getLogger(__name__)


class LatestReader:
    """Newest message of a topic, taken on demand: nothing is received into Python or
    decoded between reads. Only for topics where the latest value is all that matters
    (create with Ros2Utils.create_latest_reader)."""

    def __init__(self, sub, clock=time.monotonic):
        self._sub = sub
        self._clock = clock
        self.msg = None     # newest message received so far (kept when nothing new arrives)
        self.stamp = None   # local time (monotonic) when self.msg was received
        self._new = False   # self.msg not yet returned by take()

    def _poll(self):
        # the call rclpy's own executor uses to take a message (not public api: kept here only)
        with self._sub.handle:
            r = self._sub.handle.take_message(self._sub.msg_type, self._sub.raw)
        if r is not None:
            self.msg, self.stamp, self._new = r[0], self._clock(), True

    def take(self):
        """Newest message not returned by take() yet, or None (e.g. for a periodic sender
        that must not send the same message twice)."""
        self._poll()
        if not self._new:
            return None
        self._new = False
        return self.msg

    def latest(self):
        """Newest message received (None if none yet); does not affect take()."""
        self._poll()
        return self.msg

    def age(self):
        """Seconds since the last message was taken (inf if none yet)."""
        return math.inf if self.stamp is None else self._clock() - self.stamp


class Ros2Utils:

    @staticmethod
    def master_alive():
        return True
     
    def __init__(self) -> None:
        
        # init 
        rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
        self.node = Node('xbot2_gui_server')
        self.ros_version = 2

        # node of the latest readers: no executor spins it (if one waited on the
        # readers, it would take their messages first)
        self._reader_node = Node('xbot2_gui_server_readers')
        print('ROS2 initialized')

        # robot description subscriber if on ros2
        self.urdf = None

        def on_robot_desc_recv(msg):
            if self.urdf is None:
                print('ros2: got urdf')
            self.urdf = msg.data
            self.urdf_sub = None
        
        self.urdf_sub = self.create_subscription(String, 
                                                'xbotcore/robot_description', 
                                                on_robot_desc_recv, 
                                                queue_size=1,
                                                latch=True)
        
    def get_urdf(self):
        return self.urdf


    def now(self):
        now = self.node.get_clock().now()
        def to_sec(self):
            return self.nanoseconds * 1e-9
        now.to_sec = types.MethodType(to_sec, now)
        return now


    def timestamp_to_sec(self, ts):
        return Time.from_msg(ts).nanoseconds * 1e-9


    async def spin_node(self, period_sec=0.01):
        # an exception in a ros callback escapes spin_once: log it and keep spinning
        # (letting it through would end this task, and all ros processing with it)
        errors = ThrottledErrors(logger, 'ros callback')
        while True:
            try:
                rclpy.spin_once(self.node, timeout_sec=period_sec)
            except Exception as e:
                if not rclpy.ok():
                    raise
                errors.error(e)
            await asyncio.sleep(0.001)


    def create_latest_reader(self, msg_class, name, best_effort=False, raw=False) -> LatestReader:
        """Subscription read on demand (see LatestReader), in place of a callback that only
        stores the message: for high rate topics consumed at a lower rate."""
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT if best_effort else QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1
        )
        sub = self._reader_node.create_subscription(msg_class, name, lambda _: None,
                                                    qos_profile=qos_profile, raw=raw)
        return LatestReader(sub)


    def create_subscription(self, msg_class, name, callback, queue_size, latch=False, best_effort=False):
        
        if latch:
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        else:
            durability=QoSDurabilityPolicy.VOLATILE

        if best_effort:
            reliability=QoSReliabilityPolicy.BEST_EFFORT
        else:
            reliability=QoSReliabilityPolicy.RELIABLE

        qos_profile = QoSProfile(
            reliability=reliability,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=durability,
            depth=queue_size
        )
        
        return self.node.create_subscription(msg_class, name, callback, qos_profile=qos_profile)
    
    def destroy_subscription(self, sub):
        self.node.destroy_subscription(sub)

    def create_publisher(self, msg_class, name, queue_size):
        return self.node.create_publisher(msg_class, name, queue_size)
    

    def create_client(self, srv_class, name):
        return self.node.create_client(srv_class, name)
    

    async def wait_for_server(self, client, timeout_sec=-1):
        tf = self.node.get_clock().now() + rclpy.duration.Duration(seconds=timeout_sec)
        while timeout_sec < 0 or self.node.get_clock().now() < tf:
            if client.wait_for_service(timeout_sec=0.005):
                return True
            await asyncio.sleep(0.1)
        raise TimeoutError(f'service {client.srv_name}: wait_for_server exceeded timeout')
    
    
    async def call(self, client, timeout_sec, **kwargs):
        req = client.srv_type.Request(**kwargs)
        future = client.call_async(req)
        tf = self.node.get_clock().now() + rclpy.duration.Duration(seconds=timeout_sec)
        while timeout_sec < 0 or self.node.get_clock().now() < tf:
            if future.done():
                return future.result()
            await asyncio.sleep(0.1)
        raise TimeoutError(f'service {client.srv_name}: call exceeded timeout')
   
    
    def get_package_share_directory(self, name):
       return ament_index_python.get_package_share_directory(name)
    
    
    def get_topic_names_and_types(self):
        return self.node.get_topic_names_and_types()
