"""Check the cradle claw against the arm solver, the cube and the pickup post."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

from mobile_manipulator.manipulation import (
    CLOSED, CUBE_SIZE, JAW_OPEN_Y, JAW_STROKE, JAW_THICKNESS, LIP_DROP, OPEN,
    RELEASE_LATERAL, RELEASE_REACH, TCP_OFFSET, arm_angles, jaw_gap, release_point)

ROOT = Path(__file__).resolve().parents[1]
CLAW = ('wrist_link', 'left_finger', 'right_finger', 'left_lip', 'right_lip')
SIDES = (('left', 1), ('right', -1))


@pytest.fixture(scope='module')
def robot():
    path = ROOT / 'description/mobile_manipulator.urdf.xacro'
    return ET.fromstring(xacro.process_file(str(path)).toxml())


def vec(text):
    return np.array([float(v) for v in text.split()])


def offset(element):
    origin = element.find('origin')
    return np.zeros(3) if origin is None else vec(origin.get('xyz', '0 0 0'))


def frame(robot, link, travel):
    """Origin of a claw link in wrist_link. The claw joints have no rotation."""
    position = np.zeros(3)
    while link != 'wrist_link':
        joint = robot.find(f"joint/child[@link='{link}']/..")
        origin = joint.find('origin')
        assert origin is None or not np.any(vec(origin.get('rpy', '0 0 0')))
        position += offset(joint)
        if joint.get('type') == 'prismatic':
            position += vec(joint.find('axis').get('xyz'))*travel
        link = joint.find('parent').get('link')
    return position


def boxes(robot, link, travel):
    """Collision boxes of a claw link as (low, high) corners in wrist_link."""
    base = frame(robot, link, travel)
    result = []
    for collision in robot.findall(f"link[@name='{link}']/collision"):
        size = vec(collision.find('geometry/box').get('size'))
        centre = base + offset(collision)
        result.append((centre - size/2, centre + size/2))
    return result


def inboard(box, sign):
    """Distance of a box's inner edge from the claw centre line."""
    low, high = box
    return sign*(low[1] if sign > 0 else high[1])


def cube():
    """The cube held at the TCP, as it sits on the post at grasp height."""
    centre = np.array([TCP_OFFSET, 0., 0.])
    return centre - CUBE_SIZE/2, centre + CUBE_SIZE/2


def post():
    """The pickup post relative to the cube centre, from the world file."""
    world = ET.parse(ROOT / 'worlds/indoor.sdf')
    model = world.find(".//model[@name='post']")
    pose = vec(model.findtext('pose'))[:3]
    size = vec(model.find('.//collision/geometry/box').findtext('size'))
    resting = pose + [0., 0., size[2]/2 + CUBE_SIZE/2]
    centre = pose - resting + [TCP_OFFSET, 0., 0.]
    return centre - size/2, centre + size/2


def test_claw_matches_arm_solver(robot):
    tcp = robot.find("joint[@name='gripper_tcp_joint']")
    assert tcp.find('parent').get('link') == 'wrist_link'
    assert offset(tcp) == pytest.approx([TCP_OFFSET, 0., 0.])
    for side, sign in SIDES:
        joint = robot.find(f"joint[@name='{side}_finger_joint']")
        assert offset(joint)[1] == pytest.approx(sign*JAW_OPEN_Y)
        assert float(joint.find('limit').get('upper')) == pytest.approx(JAW_STROKE)
        (low, high), = boxes(robot, f'{side}_finger', 0.)
        assert high[1]-low[1] == pytest.approx(JAW_THICKNESS)
        assert (low[0]+high[0])/2 == pytest.approx(TCP_OFFSET)
    (left_low, _), = boxes(robot, 'left_finger', CLOSED[0])
    (_, right_high), = boxes(robot, 'right_finger', CLOSED[1])
    assert left_low[1]-right_high[1] == pytest.approx(jaw_gap(CLOSED[0]))
    # Closed jaws touch the cube without crushing it. Open jaws leave room to descend.
    assert 0 < jaw_gap(CLOSED[0])-CUBE_SIZE < 0.001
    assert jaw_gap(OPEN[0])-CUBE_SIZE > 0.06
    assert OPEN[0] == 0 and CLOSED[0] <= JAW_STROKE


def test_lips_slide_under_the_cube_and_clear_the_post(robot):
    cube_low, _ = cube()
    _, post_high = post()
    for side, sign in SIDES:
        lip = boxes(robot, f'{side}_lip', CLOSED[0])[0]
        assert -lip[1][2] == pytest.approx(LIP_DROP)
        # The lips pass below the cube while closing, then carry it when lifted.
        assert cube_low[2]-lip[1][2] >= 0.005
        assert CUBE_SIZE/2-inboard(lip, sign) >= 0.01
        assert inboard(lip, sign)-post_high[1] >= 0.005
        open_lip = boxes(robot, f'{side}_lip', OPEN[0])[0]
        assert inboard(open_lip, sign)-CUBE_SIZE/2 >= 0.01


def test_cradle_stops_cage_the_cube_without_touching_it(robot):
    cube_low, cube_high = cube()
    post_low, post_high = post()
    for side, sign in SIDES:
        lip, *stops = boxes(robot, f'{side}_lip', CLOSED[0])
        assert len(stops) == 2
        assert sorted(np.sign([s[0][0]-TCP_OFFSET for s in stops])) == [-1, 1]
        for low, high in stops:
            # Along the jaws the stops clear the cube faces and the post.
            assert max(low[0]-cube_high[0], cube_low[0]-high[0]) >= 0.015
            assert max(low[0]-post_high[0], post_low[0]-high[0]) > 0
            # They stay below the cube while the jaws close, then rise beside it.
            assert cube_low[2]-high[2] >= 0.001
            assert high[2]-lip[1][2] >= 0.005
            assert inboard((low, high), sign) < CUBE_SIZE/2


def test_jaws_stay_apart_over_the_whole_stroke(robot):
    for travel in np.linspace(0., JAW_STROKE, 12):
        left = boxes(robot, 'left_finger', travel)+boxes(robot, 'left_lip', travel)
        right = boxes(robot, 'right_finger', travel)+boxes(robot, 'right_lip', travel)
        for a_low, a_high in left:
            for b_low, b_high in right:
                assert np.any(a_low >= b_high) or np.any(b_low >= a_high)


def stl_corners(path):
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    layout = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('extra', '<u2')])
    points = np.frombuffer(data, layout, count, 84)['vertices'].reshape(-1, 3)
    low, high = points.min(axis=0), points.max(axis=0)
    return np.array([[x, y, z] for x in (low[0], high[0])
                     for y in (low[1], high[1]) for z in (low[2], high[2])])


def rotation(rpy):
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def test_claw_visuals_stay_inside_the_camera_self_filter(robot):
    """MoveIt removes the robot from the camera cloud using padded collision shapes."""
    sensors = ROOT.parent/'mobile_manipulator_moveit_config/config/sensors_3d.yaml'
    padding = yaml.safe_load(sensors.read_text())['camera']['padding_offset']
    for link in robot.findall('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is not None:
                assert (ROOT/'meshes'/Path(mesh.get('filename')).name).is_file()
    for name in CLAW:
        link = robot.find(f"link[@name='{name}']")
        limits = [corner for low, high in boxes(robot, name, 0.) for corner in (low, high)]
        base = frame(robot, name, 0.)
        low, high = np.min(limits, axis=0)-base, np.max(limits, axis=0)-base
        for visual in link.findall('visual'):
            origin = visual.find('origin')
            corners = stl_corners(ROOT/'meshes'/Path(visual.find('geometry/mesh').get('filename')).name)
            placed = corners @ rotation(vec(origin.get('rpy', '0 0 0'))).T + offset(visual)
            assert np.all(placed.min(axis=0) >= low-padding+0.005), name
            assert np.all(placed.max(axis=0) <= high+padding-0.005), name


def test_camera_meshes_fit_inside_the_link_collision_box(robot):
    link = robot.find("link[@name='camera_link']")
    collision = vec(link.find('collision/geometry/box').get('size'))
    extents = {}
    for visual in link.findall('visual'):
        mesh = visual.find('geometry/mesh')
        corners = stl_corners(ROOT/'meshes'/Path(mesh.get('filename')).name)
        placed = corners * vec(mesh.get('scale', '1 1 1'))
        placed = placed @ rotation(vec(visual.find('origin').get('rpy', '0 0 0'))).T + offset(visual)
        assert np.all(placed.min(axis=0) >= -collision/2)
        assert np.all(placed.max(axis=0) <= collision/2)
        extents[Path(mesh.get('filename')).name] = placed

    body = extents['camera.stl']
    assert (body.min(axis=0) + body.max(axis=0)) / 2 == pytest.approx([0., 0., 0.], abs=1e-6)
    # Metre-scale optics on the +X face, not the old millimetre Pi Camera STL.
    optics = np.vstack([extents['camera_lens.stl'], extents['camera_glass.stl']])
    assert optics[:, 0].max() == pytest.approx(0.020, abs=1e-4)
    assert optics[:, 0].max() > body[:, 0].max()


@pytest.mark.parametrize('dx,dy,yaw', [(-0.09, 0., 0.), (0., 0.09, 0.05), (0.09, -0.09, -0.05),
                                      (-0.06, -0.06, 0.1), (0., 0., 0.)])
def test_release_point_is_reachable_near_the_platform(dx, dy, yaw):
    platform = (4.0, 1.5)
    x, y = 3.24+dx, 1.5+dy
    rx, ry = release_point((x, y, yaw), platform)
    assert RELEASE_REACH[0] <= rx <= RELEASE_REACH[1]
    assert abs(ry) <= RELEASE_LATERAL
    for height in (0.566, 0.70, 0.71):
        assert all(abs(q) < 2.6 for q in arm_angles(rx, ry, height))


def test_release_point_aims_at_the_platform_when_in_reach():
    assert release_point((3.35, 1.52, 0.), (4.0, 1.5)) == pytest.approx((0.65, -0.02))
    # A quarter turn: the platform centre lies 0.66 m ahead along +y.
    assert release_point((4.0, 0.84, np.pi/2), (4.0, 1.5)) == pytest.approx((0.66, 0.))
