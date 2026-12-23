"""Tests for GET /nav_viz/info: which streams have data to show."""

import asyncio
import json
import sys
from pathlib import Path


SERVER_SRC = Path(__file__).parents[1] / 'src'
sys.path.insert(0, str(SERVER_SRC))

import xbot2_gui_server.nav_viz as nav_viz  # noqa: E402


class FakeRosHandle:
    """A ROS graph with publishers on the given topics."""

    def __init__(self, published=()):
        self.published = set(published)

    def count_publishers(self, name):
        return 1 if name in self.published else 0


class FakeServer:

    def __init__(self):
        self.routes = {}

    def register_ws_coroutine(self, coroutine):
        pass

    def add_route(self, method, path, handler, name):
        self.routes[(method, path)] = handler


def info(published, config=None):
    original = nav_viz.ros_handle
    nav_viz.ros_handle = FakeRosHandle(published)
    try:
        server = FakeServer()
        nav_viz.NavVizHandler(server, config or {})
        response = asyncio.run(server.routes[('GET', '/nav_viz/info')](None))
        return json.loads(response.text)
    finally:
        nav_viz.ros_handle = original


def test_nothing_published():
    res = info([])
    assert res['available'] is False
    assert res['streams']['heightmap']['available'] is False
    assert res['streams']['local_plan']['available'] is False
    # the pose comes from tf: not known from the graph
    assert res['streams']['base_pose']['available'] is None


def test_height_map_published():
    res = info([nav_viz.DEFAULT_CONFIG['streams']['heightmap']['topic']])
    assert res['available'] is True
    assert res['streams']['heightmap']['available'] is True
    assert res['streams']['global_plan']['available'] is False


def test_plan_published():
    res = info([nav_viz.DEFAULT_CONFIG['streams']['global_plan']['topic']])
    assert res['available'] is True


def test_odometry_alone_is_not_enough():
    # the velocity stream's odometry says nothing about a map or a plan
    res = info([nav_viz.DEFAULT_CONFIG['streams']['base_velocity']['meas_topic']])
    assert res['streams']['base_velocity']['available'] is True
    assert res['available'] is False


def test_configured_topic():
    res = info(['/my/map'], {'streams': {'heightmap': {'topic': '/my/map'}}})
    assert res['available'] is True
    assert res['streams']['heightmap']['topic'] == '/my/map'
