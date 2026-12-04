from aiohttp import web

from urdf_parser_py import urdf as urdf_parser
from scipy.spatial.transform import Rotation as R

from .server import ServerBase
from . import utils

# ros handle
from . import ros_utils
ros_handle : ros_utils.RosWrapper = ros_utils.ros_handle

# class RoundingFloat(float):
#     __repr__ = staticmethod(lambda x: format(x, '.3f'))

# json.encoder.c_make_encoder = None
# json.encoder.float = RoundingFloat

class VisualHandler:

    def __init__(self, srv: ServerBase, config=dict()) -> None:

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



