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

        return web.json_response(self.mesh_entities(model))


    @staticmethod
    def mesh_entities(model):
        """
        Visual geometries of all links, keyed by a unique name ('link', 'link:1', ...);
        each entry has the owning 'link' and its own origin
        """
        visuals = dict()

        # named materials can be defined once at robot level
        materials = {m.name: m for m in model.materials}

        for l in model.links:

            for i, v in enumerate(l.visuals):

                if v.origin is None:
                    origin = {
                        'origin_xyz': [0, 0, 0],
                        'origin_rot': [0, 0, 0, 1]
                    }
                else:
                    origin = {
                        'origin_xyz': list(v.origin.xyz or [0, 0, 0]),
                        'origin_rot': R.from_euler('xyz', v.origin.rpy or [0, 0, 0]).as_quat().tolist()
                    }

                g = v.geometry

                if isinstance(g, urdf_parser.Mesh):
                    entity = {
                        'type': 'MESH',
                        'filename': g.filename,
                        'scale': list(g.scale or [1, 1, 1]),
                    }
                elif isinstance(g, urdf_parser.Cylinder):
                    entity = {
                        'type': 'CYLINDER',
                        'filename': '#CYLINDER',
                        'radius': g.radius*1000,
                        'length': g.length*1000,
                        'scale': [0.001, 0.001, 0.001]
                    }
                elif isinstance(g, urdf_parser.Sphere):
                    # built-in sphere has a 1 m diameter at scale 0.01
                    d = 2*g.radius
                    entity = {
                        'type': 'SPHERE',
                        'filename': '#SPHERE',
                        'scale': [d*0.01, d*0.01, d*0.01]
                    }
                elif isinstance(g, urdf_parser.Box):
                    # built-in cube has a 1 m side at scale 0.01
                    entity = {
                        'type': 'BOX',
                        'filename': '#BOX',
                        'scale': [x*0.01 for x in g.size]
                    }
                else:
                    continue

                # urdf color (rgba), if any
                mat = v.material
                if mat is not None and mat.color is None and mat.name in materials:
                    mat = materials[mat.name]
                if mat is not None and mat.color is not None:
                    entity['color'] = list(mat.color.rgba)

                key = l.name if i == 0 else f'{l.name}:{i}'
                visuals[key] = {**origin, **entity, 'link': l.name}

        return visuals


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



