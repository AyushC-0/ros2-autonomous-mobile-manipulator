"""Check kinematics, perception and scene consistency."""

from math import cos, sin
from pathlib import Path
import re
from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Transform
import numpy as np
import pytest
import yaml

from mobile_manipulator import object_detector, scan_filter
from mobile_manipulator.manipulation import OPEN, release_point
from mobile_manipulator.mission_controller import Mission, arm_angles
from mobile_manipulator.object_detector import block_center


@pytest.mark.parametrize('x,y,z', [(0.43, 0., 0.88), (0.63, 0.02, 0.54),
                                   (0.64, 0., 0.566), (0.69, -0.01, 0.70)])
def test_reach(x, y, z):
    yaw, a, b, c = arm_angles(x, y, z)
    assert all(abs(q) < 2.6 for q in (yaw, a, b, c))
    assert a+b+c == pytest.approx(0)
    radius = 0.32*cos(a) + 0.30*cos(a+b) + 0.12
    assert radius*cos(yaw) == pytest.approx(x)
    assert radius*sin(yaw) == pytest.approx(y)
    assert 0.55-0.32*sin(a)-0.30*sin(a+b) == pytest.approx(z)


def test_unreachable():
    with pytest.raises(RuntimeError):
        arm_angles(1., 0., 0.54)


def test_docking_stops_and_reacquires_after_stale_detection():
    node = Mock()
    clock = 0.0
    initial = SimpleNamespace(x=0.79, y=0.0)
    aligned = SimpleNamespace(x=0.635, y=0.0)
    node.sim_time.side_effect = lambda: clock

    def wait(seconds):
        nonlocal clock
        clock += seconds

    def locate(**kwargs):
        if node.locate.call_count == 1:
            node.target = initial
        else:
            command = node.stop.publish.call_args.args[0]
            assert command.linear.x == command.angular.z == 0.0
            node.target = aligned
        node.last_seen = clock
        return node.target

    node.wait.side_effect = wait
    node.locate.side_effect = locate
    assert Mission.fine_approach(node) is aligned
    node.stage.assert_called_once_with('Reacquiring RGB-D target')
    assert node.locate.call_count == 3
    assert any(call.args[0].linear.x > 0 for call in node.stop.publish.call_args_list)
    assert node.stop.publish.call_args.args[0].linear.x == 0.0


def test_release_uses_the_measured_pose():
    node = Mock()
    node.platform = [4.0, 1.5]
    # Nav2 stopped 6 cm short of the 3.24 m goal and 2 cm left of the aisle.
    node.pose.return_value = (3.18, 1.52, 0.0)
    Mission.release(node)
    table, *_, clear = node.table.call_args_list
    assert table.args[:2] == pytest.approx((0.82, -0.02))
    assert table.args[2:] == (True, pytest.approx(0.0))
    assert clear.args == ()
    moves = [call.args[0] for call in node.move.call_args_list]
    assert moves[0] == pytest.approx(arm_angles(0.70, -0.02, 0.70))
    assert moves[1] == pytest.approx(arm_angles(0.70, -0.02, 0.566))
    assert moves[2] == OPEN
    assert moves[-1] == pytest.approx(arm_angles(0.43, 0., 0.88))


def test_red_cube():
    image = np.zeros((21, 21, 3), np.uint8)
    depth = np.ones((21, 21))
    k = [100., 0., 10., 0., 100., 10.]
    tf = Transform()
    tf.rotation.w = 1.
    assert block_center(image, depth, k, tf) is None
    image[6:15, 6:15, 2] = 255
    tf.rotation.x = tf.rotation.z = -0.5
    tf.rotation.y = tf.rotation.w = 0.5
    assert block_center(image, depth, k, tf) == pytest.approx((1.04, 0., 0.))
    depth[:] = np.nan
    assert block_center(image, depth, k, tf) is None


def test_sensor_geometry_matches_description():
    root = Path(__file__).resolve().parents[1]
    desc = (root / 'description/mobile_manipulator.urdf.xacro').read_text()

    def mount(child):
        tag = re.search(r'<xacro:mount\b[^>]*child="%s"[^>]*/>' % child, desc)
        assert tag, f'Missing mount for {child}'
        xyz = [float(v) for v in re.search(r'xyz="([^"]+)"', tag.group(0)).group(1).split()]
        rpy = re.search(r'rpy="([^"]+)"', tag.group(0))
        return xyz, ([float(v) for v in rpy.group(1).split()] if rpy else None)

    chassis_z = mount('chassis')[0][2]
    camera_z = mount('camera_link')[0][2]
    pitch = mount('camera_link')[1][1]
    assert chassis_z + mount('camera_mount')[0][2] + camera_z == pytest.approx(
        object_detector.CAMERA_HEIGHT)
    assert pitch == pytest.approx(object_detector._PITCH_RAD)
    assert mount('lidar_link')[0][0] == pytest.approx(scan_filter.LIDAR_X)


def test_world():
    root = Path(__file__).resolve().parents[1]
    world = ET.parse(root / 'worlds/indoor.sdf')
    cube = world.find(".//model[@name='cube']")
    assert cube.findtext('static') == 'false'
    assert world.find('.//plugin[@name="gz::sim::systems::Sensors"]') is not None
    nav = yaml.safe_load((root / 'config/nav2_params.yaml').read_text())
    for node, field in [('amcl', 'base_frame_id'), ('slam_toolbox', 'base_frame')]:
        assert nav[node]['ros__parameters'][field] == 'base_link'


def test_map_matches_world_obstacles():
    root = Path(__file__).resolve().parents[1]
    world = ET.parse(root / 'worlds/indoor.sdf')
    meta = yaml.safe_load((root / 'maps/indoor.yaml').read_text())
    mission = yaml.safe_load((root / 'config/mission.yaml').read_text())[
        'mission_controller']['ros__parameters']
    nav = yaml.safe_load((root / 'config/nav2_params.yaml').read_text())
    ox, oy, _ = meta['origin']
    res = meta['resolution']
    tokens = []
    for line in (root / 'maps' / meta['image']).read_text().splitlines():
        tokens.extend(line.split('#', 1)[0].split())
    assert tokens[0] == 'P2'
    w, h = int(tokens[1]), int(tokens[2])
    pixels = list(map(int, tokens[4:]))

    def cell(x, y):
        c = int((x - ox) / res)
        r = h - 1 - int((y - oy) / res)
        return pixels[r * w + c]

    for name in ('cabinet', 'aisle_obstacle', 'pickup', 'delivery'):
        model = world.find(f".//model[@name='{name}']")
        assert model is not None, f'Missing model {name}'
        cx, cy = map(float, model.findtext('pose').split()[:2])
        assert cell(cx, cy) == 0, f'{name} center ({cx}, {cy}) not occupied in map'

    route = mission['hurdle_route']
    waypoints = [(0.0, 0.0), mission['search'][:2], route[:2], route[2:],
                 mission['delivery'][:2], (0.35, 1.5)]
    for wx, wy in waypoints:
        assert cell(wx, wy) == 254, f'Waypoint ({wx}, {wy}) is not free in map'

    obstacle = world.find(".//model[@name='aisle_obstacle']")
    cx, cy = map(float, obstacle.findtext('pose').split()[:2])
    sx, sy = map(float, obstacle.find('.//collision/geometry/box/size').text.split()[:2])
    inflation = nav['global_costmap']['global_costmap']['ros__parameters'][
        'inflation_layer']['inflation_radius']
    assert cx-sx/2-route[0] > inflation
    assert route[3]-(cy+sy/2) > inflation

    pickup = world.find(".//model[@name='pickup']")
    half_width = float(pickup.findtext('.//collision/geometry/box/size').split()[0])/2
    goal_tolerance = nav['controller_server']['ros__parameters'][
        'general_goal_checker']['xy_goal_tolerance']
    standoff = mission['approach_distance']
    # Nav2 can stop anywhere within its goal tolerance. Keep the standoff
    # outside the inflated platform and within the camera docking range.
    assert standoff-goal_tolerance-half_width > inflation
    assert 0.52 < standoff-goal_tolerance and standoff+goal_tolerance < 0.95

    delivery = world.find(".//model[@name='delivery']")
    cx, cy = map(float, delivery.findtext('pose').split()[:2])
    sx, sy = map(float, delivery.find('.//collision/geometry/box/size').text.split()[:2])
    dx = max(abs(mission['delivery'][0]-cx)-sx/2, 0)
    dy = max(abs(mission['delivery'][1]-cy)-sy/2, 0)
    assert (dx**2+dy**2)**0.5 > inflation
    assert mission['platform'] == pytest.approx([cx, cy])
    # Wherever Nav2 stops inside its tolerance, the measured release keeps
    # the whole cube on the platform.
    for ex in (-goal_tolerance, 0., goal_tolerance):
        for ey in (-goal_tolerance, 0., goal_tolerance):
            x, y = mission['delivery'][0]+ex, mission['delivery'][1]+ey
            rx, ry = release_point((x, y, mission['delivery'][2]), mission['platform'])
            assert abs(x+rx-cx)+0.04 <= sx/2
            assert abs(y+ry-cy)+0.04 <= sy/2
