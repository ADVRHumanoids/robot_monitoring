import logging
import asyncio
from aiohttp import web
import json
import zmq

# ros handle
from . import ros_utils
ros_handle : ros_utils.RosWrapper = ros_utils.ros_handle

from std_srvs.srv import SetBool, Trigger
from geometry_msgs.msg import TwistStamped, Twist
try:
    from cartesian_interface_ros.srv import SetControlMode, GetTaskList, GetCartesianTaskInfo
except ModuleNotFoundError:
    # no CartesIO: only plain Twist topics are offered
    GetTaskList = None

from .server import ServerBase
from . import utils

logger = logging.getLogger(__name__)


class CartesianHandler:

    def __init__(self, srv: ServerBase, config=dict()) -> None:

        # config
        self.rate = config.get('rate', 10.0)

        # distal link of each task: the frame of its velocity commands
        self.distal_links = {}

        # save server object, register our handlers
        self.srv = srv
        self.srv.register_ws_coroutine(self.handle_ws_msg)
        self.srv.schedule_task(self.run())
        self.srv.add_route('GET', '/cartesian/get_task_list',
                           self.cartesian_get_task_list_handler,
                           'cartesian_get_task_list')
        self.srv.add_route('PUT', '/cartesian/{task_name}/set_control_mode',
                           self.cartesian_set_control_mode_handler,
                           'cartesian_set_control_mode')
        self.srv.add_route('GET', '/cartesian/{task_name}/get_cartesian_task_properties',
                           self.cartesian_get_cartesian_task_properties_handler,
                           'cartesian_get_cartesian_task_properties')

        # vel ref pub
        self.vref_pub = None
        
        # zmq publisher
        zmq_pub_remote = config.get('zmq_pub_remote', None)
        self.cmd_socket = None
        if zmq_pub_remote is not None:
            print('zmq_pub_remote=', zmq_pub_remote)
            context = zmq.Context()
            self.cmd_socket = context.socket(zmq.PUB)
            self.cmd_socket.connect(zmq_pub_remote)

    
    @staticmethod
    def _has_subscribers(topic):
        try:
            infos = ros_handle.node.get_subscriptions_info_by_topic(topic)
        except Exception:
            return False
        return any(not i.node_name.startswith('xbot2_gui_server') for i in infos)

    @utils.handle_exceptions
    async def cartesian_get_task_list_handler(self, request):

        names, types = [], []
        
        # get cartesio tasks
        if GetTaskList is not None:
            try:
                get_task_list = ros_handle.create_client(GetTaskList, 'cartesian/get_task_list')
                res = await ros_handle.call(get_task_list, 0.2)
                names, types = list(res.names), list(res.types)
            except TimeoutError:
                pass

        # get topic names from ros master
        topic_name_type_list = ros_handle.get_topic_names_and_types()

        # filter those with nice type
        twist_topics = list()
        for tname, ttypes in topic_name_type_list:
            if 'geometry_msgs/msg/Twist' in ttypes or 'geometry_msgs/Twist' == ttypes:
                twist_topics.append(tname)

        # topics someone listens to first (not counting this server's own nodes,
        # e.g. nav_viz reading the commands), then by name
        twist_topics.sort(key=lambda t: (not self._has_subscribers(t), t))

        # get topic names from ros master
        for tname in twist_topics:
            names.append(tname)
            types.append('SimpleTopic')

        return web.Response(text=json.dumps(
            {
                'success': True, 
                'message': 'ok',
                'names': names,
                'types': types,
            }
        ))


    @utils.handle_exceptions
    async def cartesian_get_cartesian_task_properties_handler(self, request):

        # we need the task name and ctrl mode
        task_name = request.match_info.get('task_name', None)
        if task_name is None:
            raise ValueError('no task name specified in url')

        # call service
        srv_name = f'cartesian/{task_name}/get_cartesian_task_properties'
        get_cartesian_task_properties = ros_handle.create_client(GetCartesianTaskInfo, srv_name)
        res = await ros_handle.call(get_cartesian_task_properties, 1.0)

        return web.Response(text=json.dumps(
            {
                'success': True,
                'message': 'ok',
                'base_link': res.base_link,
                'distal_link': res.distal_link,
                'control_mode': res.control_mode,

            }
        ))


    async def run(self):
        pass
    

    @utils.handle_exceptions
    async def cartesian_set_control_mode_handler(self, request):

        # parse body into a python dict
        body = await request.text()
        body = json.loads(body)
        logger.debug(f'{request.path}: {body}')

        # we need the task name and ctrl mode
        task_name = request.match_info.get('task_name', None)
        if task_name is None:
            raise ValueError('no task name specified in url')
        control_mode = body['control_mode']

        # call service
        ctrl_mode_srv = ros_handle.create_client(SetControlMode, f'cartesian/{task_name}/set_control_mode')
        res = await ros_handle.call(ctrl_mode_srv, 1.0, ctrl_mode=control_mode)

        # respond to client
        return web.Response(text=json.dumps(
            {
                'success': res.success,
                'message': res.message,
            }
        ))


    async def handle_ws_msg(self, msg, proto, ws):
        if msg['type'] == 'velocity_command':
            await self.handle_velocity_command(msg)


    async def handle_velocity_command(self, msg):

        task_name = msg['task_name']

        if(len(task_name) == 0):
            logger.debug('velocity command with empty task name, skipping')
            return
        
        simple_topic_prefix = '[simple topic] '
        if task_name.startswith(simple_topic_prefix):
            topic_name = task_name[len(simple_topic_prefix):]
            if self.cmd_socket and topic_name == 'ZMQ':
                print('send to zmq', msg)
                self.cmd_socket.send_json(msg)
                return
            TopicType = Twist
        else:
            topic_name = f'/cartesian/{task_name}/velocity_reference'
            TopicType = TwistStamped

        if self.vref_pub is None or self.vref_pub.topic_name != topic_name:
            try:
                print(f'unregistering {self.vref_pub.name}')
            except:
                pass
            print(f'advertising {topic_name}')
            self.vref_pub = ros_handle.create_publisher(TopicType, topic_name, queue_size=1)


        rosmsg = TopicType()

        if TopicType is TwistStamped:
            # CartesIO reads frame_id as a link: the task name is not one in general
            if task_name not in self.distal_links:
                client = ros_handle.create_client(GetCartesianTaskInfo, f'cartesian/{task_name}/get_cartesian_task_properties')
                res = await ros_handle.call(client, 1.0)
                self.distal_links[task_name] = res.distal_link
            rosmsg.header.stamp = ros_handle.now().to_msg()
            rosmsg.header.frame_id = self.distal_links[task_name]
            twist = rosmsg.twist
        else:
            twist = rosmsg

        vref = msg['vref']
        twist.linear.x = float(vref[0])
        twist.linear.y = float(vref[1])
        twist.linear.z = float(vref[2])
        twist.angular.x = float(vref[3])
        twist.angular.y = float(vref[4])
        twist.angular.z = float(vref[5])

        self.vref_pub.publish(rosmsg)


