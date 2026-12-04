import asyncio
from aiohttp import web
import json

from urdf_parser_py import urdf as urdf_parser
from scipy.spatial.transform import Rotation as R

from .server import ServerBase
from . import utils

# ros handle
from . import ros_utils
ros_handle : ros_utils.RosWrapper = ros_utils.ros_handle

from sensor_msgs.msg import Range

from functools import partial

# class RoundingFloat(float):
#     __repr__ = staticmethod(lambda x: format(x, '.3f'))

# json.encoder.c_make_encoder = None
# json.encoder.float = RoundingFloat

class VisualHandler:

    def __init__(self, srv: ServerBase, config=dict()) -> None:

        # config
        self.rate = config.get('rate', 10.0)

        # save server object, register our handlers
        self.srv = srv

        self.srv.add_route('GET', '/visual/get_mesh/{uri}',
                           self.visual_get_mesh_handler,
                           'visual_get_mesh_handler')

        self.srv.add_route('GET', '/visual/get_mesh_entities',
                           self.visual_get_mesh_entities,
                           'visual_get_mesh_entities')

        # self.srv.add_route('GET', '/visual/get_mesh_tfs',
        #                    self.visual_get_mesh_tfs,
        #                    'visual_get_mesh_tfs')         

        self.srv.add_route('GET', '/visual/get_sonar',
                           self.visual_get_sonar,
                           'visual_get_sonar')   
        
        self.srv.schedule_task(self.run())

        self.srv.register_ws_coroutine(self.handle_ws)

        # sonar topics
        sonar_topics = [
            '/bosch_uss5/ultrasound_fl_lat',      
            '/bosch_uss5/ultrasound_fl_sag',      
            '/bosch_uss5/ultrasound_fr_lat',      
            '/bosch_uss5/ultrasound_fr_sag',      
            '/bosch_uss5/ultrasound_rl_lat',      
            '/bosch_uss5/ultrasound_rl_sag',      
            '/bosch_uss5/ultrasound_rr_lat',      
            '/bosch_uss5/ultrasound_rr_sag',  
            ]
        
        self.sonar_subs = [ros_handle.create_subscription(Range, t, lambda msg: self.on_sonar_recv(msg, t), queue_size=1) for t in sonar_topics]
        self.sonar_map = {t: None for t in sonar_topics}
        self.sonar_frame_map = {t: None for t in sonar_topics}

        
    async def handle_ws(self, msg, proto, ws):
        pass

    @utils.handle_exceptions
    async def visual_get_sonar(self, req: web.Request):

        if ros_handle.ros_version != 1:
            raise RuntimeError('requires ROS1')
        
        tfl = tf.TransformListener()

        res = {}
        
        for sname, sframe in self.sonar_frame_map.items():
            await utils.to_thread(tfl.waitForTransform, source_frame=sframe, target_frame='base_link', time=rospy.Time(0), timeout=rospy.Duration(2.0))
            pos, rot = tfl.lookupTransform(source_frame=sframe, target_frame='base_link', time=rospy.Time(0))
            print(f'{sname} {sframe} {pos} {rot}')
            res[sname] = dict(pos=pos, rot=rot)

        del tfl

        return web.json_response(res)


    async def run_loop(self):

        await self.srv.udp_send_to_all({
                'type': 'sonar',
                'range': self.sonar_map
            })
                    
    async def run(self):

        async def print_err(msg):
            print(msg)

        wrapped = utils.sync_loop(self.run_loop, dt=0.1, on_exception=print_err)
        await wrapped()

    
    def on_sonar_recv(self, msg: Range, sname):

        self.sonar_frame_map[sname] = msg.header.frame_id
        self.sonar_map[sname] = msg.range


    @utils.handle_exceptions
    async def visual_get_mesh_handler(self, request):
        uri = request.match_info['uri']
        uri = uri.replace('%2F', '/')
        print('uri', uri)
        path = ros_utils.resolve_ros_uri(uri)
        if path.startswith('file://'):
            path = path[len('file://'):]
        print('URI/PATH: ', uri, path)
        return web.FileResponse(path)

    
    @utils.handle_exceptions
    async def visual_get_mesh_entities(self, request):
        
        # parse urdf
        urdf = ros_handle.get_urdf()
        urdf = urdf.replace('<texture/>', '')
        model = urdf_parser.Robot.from_xml_string(urdf)

        # get list of visuals
        visuals = dict()
        for lname, l in model.link_map.items():
            
            if l.collision is None:
                continue

            if l.collision.origin is None:
                origin = {
                    'origin_xyz': [0, 0, 0],
                    'origin_rot': [0, 0, 0, 1]
                }
            else:
                origin = {
                    'origin_xyz': l.collision.origin.xyz,
                    'origin_rot': R.from_euler('xyz', l.collision.origin.rpy).as_quat().tolist()
                }
            
            for c in l.collisions:
                if isinstance(c.geometry, urdf_parser.Mesh):
                    visuals[lname] = {
                        **origin,
                        'type': 'MESH',
                        'filename': c.geometry.filename,
                        'scale': c.geometry.scale,
                    }
                elif isinstance(c.geometry, urdf_parser.Cylinder):
                    visuals[lname] = {
                        **origin,
                        'type': 'CYLINDER',
                        'filename': '#CYLINDER',
                        'radius': c.geometry.radius*1000,
                        'length': c.geometry.length*1000,
                        'scale': [0.001, 0.001, 0.001]
                    }
        
        return web.json_response(visuals)


    # @utils.handle_exceptions
    # async def visual_get_mesh_tfs(self, request: web.Request):

    #     # tf listener
    #     tfl = tf.TransformListener()

    #     # parse urdf
    #     urdf = ros_handle.get_urdf()
    #     urdf = urdf.replace('<texture/>', '')
    #     model = urdf_parser.Robot.from_xml_string(urdf)
    #     root = 'base_link'

    #     # get list of visuals
    #     transforms = dict()
    #     for lname, l in model.link_map.items():
            
    #         for c in l.collisions:
    #             if isinstance(c.geometry, urdf_parser.Mesh):
    #                 await utils.to_thread(tfl.waitForTransform, lname, root, rospy.Time(0), timeout=rospy.Duration(1.0))
    #                 trans, rot = tfl.lookupTransform(root, lname, rospy.Time(0))
    #                 transforms[lname] = [trans, rot]
        
    #     return web.json_response(transforms)



