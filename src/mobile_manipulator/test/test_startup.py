"""Regression cases for a dropped controller-manager response."""

from types import SimpleNamespace
from unittest.mock import Mock

from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2

from mobile_manipulator.object_detector import Detector
from mobile_manipulator.start_controllers import CONTROLLERS, next_step


def test_lost_load_reply():
    joint_state, arm, hand = CONTROLLERS
    assert next_step({})[0] == 'load_controller'
    state = {joint_state: 'unconfigured'}
    action, _, req = next_step(state)
    assert action == 'configure_controller' and req.name == joint_state
    state[joint_state] = 'inactive'
    assert next_step(state)[2].activate_controllers == [joint_state]
    state[joint_state] = 'active'
    assert next_step(state)[2].name == arm
    state[arm] = 'active'
    assert next_step(state)[2].name == hand
    state[hand] = 'active'
    assert next_step(state) is None


def test_cloud_waits_for_both_fingers_and_expires():
    cloud = PointCloud2()
    cloud.header.stamp.sec = 5
    node = SimpleNamespace(pending_cloud=cloud, tf=Mock(), cloud=Mock(), get_clock=Mock())
    node.get_clock.return_value.now.return_value = Time.from_msg(
        cloud.header.stamp) + Duration(seconds=0.1)
    node.tf.can_transform.side_effect = [True, False, True, True]
    Detector.publish_cloud(node)
    node.cloud.publish.assert_not_called()
    Detector.publish_cloud(node)
    node.cloud.publish.assert_called_once_with(cloud)
    assert node.tf.can_transform.call_args.args[2] == Time.from_msg(cloud.header.stamp)
    assert node.pending_cloud is None
    node.pending_cloud = cloud
    cloud.header.stamp.sec = 4
    Detector.publish_cloud(node)
    assert node.pending_cloud is None
    assert node.cloud.publish.call_count == 1
