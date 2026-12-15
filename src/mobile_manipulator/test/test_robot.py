"""Check kinematics, perception and scene consistency."""

from math import cos, sin
from pathlib import Path
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Transform
import numpy as np
import pytest
import yaml

from mobile_manipulator.mission_controller import arm_angles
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


def test_world():
    root = Path(__file__).resolve().parents[1]
    world = ET.parse(root / 'worlds/indoor.sdf')
    cube = world.find(".//model[@name='cube']")
    assert cube.findtext('static') == 'false'
    assert world.find('.//plugin[@name="gz::sim::systems::Sensors"]') is not None
    nav = yaml.safe_load((root / 'config/nav2_params.yaml').read_text())
    for node, field in [('amcl', 'base_frame_id'), ('slam_toolbox', 'base_frame')]:
        assert nav[node]['ros__parameters'][field] == 'base_link'
