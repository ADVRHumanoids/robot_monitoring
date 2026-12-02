import asyncio
from aiohttp import web
import json

from rclpy.action import ActionClient
from std_srvs.srv import SetBool

try:
    from concert_vision.msg import BlobArray
    from concert_autonomous_drilling.action import AutoDrill
    concert_drilling_found = True
except ModuleNotFoundError:
    concert_drilling_found = False

try:
    from cartesian_interface_ros.srv import SetControlMode
except ModuleNotFoundError:
    pass

# ros handle
from . import ros_utils
ros_handle : ros_utils.RosWrapper = ros_utils.ros_handle

from .server import ServerBase
from . import utils


class ConcertHandler:
    """Drill Task page on the ROS 2 drilling demo (concert_demo, concert_autonomous_drilling)."""

    def __init__(self, srv: ServerBase, config=dict()) -> None:

        # request ui page
        self.requested_pages = ['Drill Task']

        # config
        self.rate = config.get('rate', 10.0)
        self.server_timeout = config.get('server_timeout', 3.0)

        # save server object, register our handlers
        self.srv = srv
        self.srv.schedule_task(self.run())

        self.srv.add_route('POST', '/concert/do_drill',
                           self.do_drill_handler,
                           'concert_do_drill')

        self.srv.add_route('POST', '/concert/abort_drill',
                           self.abort_drill_handler,
                           'concert_abort_drill')

        self.srv.add_route('POST', '/concert/do_drill_pattern',
                           self.do_drill_pattern_handler,
                           'concert_do_drill_pattern')

        self.srv.add_route('POST', '/concert/enable_arm',
                           self.enable_arm_handler,
                           'concert_enable_arm')

        self.srv.add_route('POST', '/concert/gcomp_switch',
                           self.gcomp_switch,
                           'concert_gcomp_switch')

        self.last_recv_marker = None
        self.autodrill_client = None
        self.autodrill_goal = None  # goal handle of the running drill, for abort

        if not concert_drilling_found:
            print('concert_vision / concert_autonomous_drilling not found: drilling unavailable')
            return

        self.markers_sub = ros_handle.create_subscription(
            BlobArray,
            config.get('blob_array_topic', '/drill_blob_detector/blob_array'),
            self.blob_array_recv,
            queue_size=1)

        self.autodrill_client = ActionClient(
            ros_handle.node,
            AutoDrill,
            config.get('auto_drill_action', '/auto_drill_node/auto_drill'))


    def blob_array_recv(self, msg):
        self.last_recv_marker = msg


    async def run(self):

        while True:

            if self.last_recv_marker is not None:

                msg = {
                    'type': 'concert_blob_array',
                    'blobs': [{'id': blob.blob_id} for blob in self.last_recv_marker.blobs]
                }

                self.last_recv_marker = None

                await self.srv.udp_send_to_all(msg)

            await asyncio.sleep(1./self.rate)


    async def _wait_future(self, future, timeout_sec=-1):
        # the node is spun by the server's spin_node task, in this event loop
        t = 0.
        while not future.done():
            if timeout_sec >= 0 and t > timeout_sec:
                raise TimeoutError('timed out waiting for the action server')
            await asyncio.sleep(0.05)
            t += 0.05
        return future.result()


    async def _call(self, srv_type, name, **kwargs):
        client = ros_handle.create_client(srv_type, name)
        try:
            await ros_handle.wait_for_server(client, self.server_timeout)
            return await ros_handle.call(client, self.server_timeout, **kwargs)
        finally:
            ros_handle.node.destroy_client(client)


    @utils.handle_exceptions
    async def enable_arm_handler(self, req):

        active = utils.str2bool(req.rel_url.query['active'])

        task_name = req.rel_url.query['task_name']

        res = await self._call(SetControlMode,
                               f'/cartesian/{task_name}/set_control_mode',
                               ctrl_mode='velocity' if active else 'position')

        return web.Response(text=json.dumps(
            {
                'success': res.success,
                'message': res.message
            }
            ))


    @utils.handle_exceptions
    async def gcomp_switch(self, req):

        active = utils.str2bool(req.rel_url.query['active'])

        # first we exit conda ros control
        await self._call(SetBool, '/cartesio/roscontrol_switch', data=False)

        # enable/disable gcomp
        res = await self._call(SetBool, '/cartesio/gcomp_switch', data=active)

        return web.Response(text=json.dumps(
            {
                'success': res.success,
                'message': res.message,
            }))


    @utils.handle_exceptions
    async def do_drill_handler(self, req):

        if self.autodrill_client is None:
            return web.Response(text=json.dumps(
            {
                'success': False,
                'message': 'concert_autonomous_drilling not found'
            }))

        if self.autodrill_goal is not None:
            return web.Response(text=json.dumps(
            {
                'success': False,
                'message': 'a drill is already running'
            }))

        blob_id = req.rel_url.query['blob_id']
        blob_depth = float(req.rel_url.query['blob_depth'])
        drill_velocity = float(req.rel_url.query['drill_velocity'])

        client = self.autodrill_client

        print('[auto_drill] waiting for server...')
        t = 0.
        while not client.server_is_ready():
            if t > self.server_timeout:
                return web.Response(text=json.dumps(
                {
                    'success': False,
                    'message': 'server unavailable'
                }))
            await asyncio.sleep(0.1)
            t += 0.1

        # goal
        goal = AutoDrill.Goal()
        goal.blob_id = blob_id
        goal.approach_velocity = 0.03
        goal.pre_approach_distance = 0.03
        goal.force_threshold = 40.0
        goal.blob_depth = blob_depth
        goal.drill_velocity = drill_velocity

        print(goal)

        # fb callback
        fb_last = None

        def on_feedback(fb_msg):
            nonlocal fb_last
            fb_last = fb_msg.feedback

        goal_handle = await self._wait_future(
            client.send_goal_async(goal, feedback_callback=on_feedback),
            self.server_timeout)

        if not goal_handle.accepted:
            return web.Response(text=json.dumps(
            {
                'success': False,
                'message': 'goal rejected'
            }))

        self.autodrill_goal = goal_handle

        try:
            result_future = goal_handle.get_result_async()

            while not result_future.done():

                if fb_last is not None:
                    await self.srv.udp_send_to_all({
                        'type': 'concert_drill_progress',
                        'status': fb_last.current_phase,
                        'error_x': fb_last.servo_fb.error_x,
                        'error_y': fb_last.servo_fb.error_y,
                        'force': fb_last.servo_fb.wrench.wrench.force.z,
                        })
                    fb_last = None

                await asyncio.sleep(0.1)

            res = result_future.result().result

        finally:
            self.autodrill_goal = None

        return web.Response(text=json.dumps(
            {
                'success': res.success,
                'message': res.message,
            }))


    @utils.handle_exceptions
    async def abort_drill_handler(self, req):

        if self.autodrill_goal is None:
            return web.Response(text=json.dumps(
            {
                'success': False,
                'message': 'action is not active',
            }))

        res = await self._wait_future(self.autodrill_goal.cancel_goal_async(),
                                      self.server_timeout)

        # the action server MAY reject the cancel request
        accepted = len(res.goals_canceling) > 0

        return web.Response(text=json.dumps(
            {
                'success': accepted,
                'message': 'cancel accepted' if accepted else 'cancel rejected by the action server',
            }))


    @utils.handle_exceptions
    async def do_drill_pattern_handler(self, req):

        # the ROS 1 pattern set click_detector / bt_node parameters: no ROS 2 counterpart
        return web.Response(text=json.dumps(
            {
                'success': False,
                'message': 'drill pattern is not available on ROS 2',
            }))
