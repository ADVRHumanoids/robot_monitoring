import asyncio
import math
import time
import types

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, TimeoutException, ShutdownException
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

        # services, actions, timers of self.node: run by spin_node, never blocking
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)

        # node of all subscriptions: no executor spins it. spin_node drains the queue of
        # each create_subscription (sub -> callback), latest readers are read on demand
        # (if an executor waited on them, it would take their messages first)
        self._reader_node = Node('xbot2_gui_server_readers')
        self._drained_subs = dict()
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


    async def spin_node(self, period_sec=0.005, max_handlers=100):
        """Every period_sec, without ever waiting in the event loop: hand each callback
        of create_subscription all the messages queued since the last time (KEEP_LAST
        queue_size: with queue_size=1 only the newest), then run the ready services,
        actions and timers of self.node.

        Subscriptions are drained by taking from their queue directly: the executor
        takes one message per subscription per wait, so a 1 kHz topic would fill its
        queue and be delivered late (and at a lower rate)."""
        # an exception in a ros callback is logged, the spinning goes on
        # (letting it through would end this task, and all ros processing with it)
        errors = ThrottledErrors(logger, 'ros callback')
        while rclpy.ok():
            for sub, callback in list(self._drained_subs.items()):
                self._drain(sub, callback, errors)
            for _ in range(max_handlers):
                try:
                    handler, _, _ = self._executor.wait_for_ready_callbacks(0)
                except (TimeoutException, ShutdownException):
                    break
                handler()
                if handler.exception() is not None:
                    errors.error(handler.exception())
            await asyncio.sleep(period_sec)

    def _drain(self, sub, callback, errors):
        # bounded: a publisher faster than the loop must not hold it here
        for _ in range(max(sub.qos_profile.depth, 1) * 4):
            if sub not in self._drained_subs:
                return  # destroyed by a callback
            try:
                with sub.handle:
                    r = sub.handle.take_message(sub.msg_type, sub.raw)
            except Exception as e:
                errors.error(e)
                return
            if r is None:
                return
            try:
                callback(r[0])
            except Exception as e:
                errors.error(e)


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


    def create_subscription(self, msg_class, name, callback, queue_size, latch=False, best_effort=False,
                            raw=False):
        """callback(msg) for every message (KEEP_LAST queue_size), called by spin_node in
        the event loop; with raw=True msg is the serialized bytes (deserialize only what
        is needed of a high rate topic)"""
        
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
        
        # not spun: its callback is called by spin_node (see there)
        sub = self._reader_node.create_subscription(msg_class, name, lambda _: None,
                                                    qos_profile=qos_profile, raw=raw)
        self._drained_subs[sub] = callback
        return sub
    
    def destroy_subscription(self, sub):
        """of create_subscription or create_latest_reader"""
        if isinstance(sub, LatestReader):
            sub = sub._sub
        self._drained_subs.pop(sub, None)
        self._reader_node.destroy_subscription(sub)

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

    def count_publishers(self, name):
        """Publishers of a topic in the ROS graph (no subscription needed)."""
        return self.node.count_publishers(name)
