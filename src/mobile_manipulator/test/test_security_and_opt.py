"""Security, boundary, and optimization regression tests."""

from math import isnan
from types import SimpleNamespace
from unittest.mock import Mock
import warnings

from geometry_msgs.msg import Transform
import numpy as np
import pytest
from sensor_msgs.msg import LaserScan

from mobile_manipulator.mission_controller import Mission
from mobile_manipulator.mission_session import _lock_name, _validated_launch_args
from mobile_manipulator.object_detector import Detector, block_center
from mobile_manipulator.scan_filter import ScanFilter


def test_scan_filter_masks_body_and_preserves_nonfinite():
    node = SimpleNamespace(
        publisher=Mock(),
        _trig_key=None,
        _cos=None,
        _sin=None,
    )
    msg = LaserScan()
    msg.angle_min = 0.0
    msg.angle_increment = float(np.pi / 2)
    # Ray 0 (0 rad): d=0.05 -> x=0.295 < 0.30, y=0.0 -> masked
    # Ray 1 (pi/2 rad): d=0.10 -> x=0.245 < 0.30, y=0.10 < 0.205 -> masked
    # Ray 2 (pi rad): d=2.0 -> x=-1.755 -> preserved
    # Ray 3 (3pi/2 rad): nan -> stays nan
    msg.ranges = [0.05, 0.10, 2.0, float('nan')]
    ScanFilter.filter(node, msg)
    node.publisher.publish.assert_called_once_with(msg)
    assert isnan(msg.ranges[0])
    assert isnan(msg.ranges[1])
    assert msg.ranges[2] == pytest.approx(2.0)
    assert isnan(msg.ranges[3])


def test_block_center_zero_calibration_and_float_parity():
    image = np.zeros((21, 21, 3), np.uint8)
    image[6:15, 6:15, 2] = 255
    depth = np.ones((21, 21), np.float32)
    tf = Transform()
    tf.rotation.x = tf.rotation.z = -0.5
    tf.rotation.y = tf.rotation.w = 0.5
    assert block_center(image, depth, [0., 0., 10., 0., 100., 10.], tf) is None
    res_u8 = block_center(image, depth, [100., 0., 10., 0., 100., 10.], tf)
    res_f32 = block_center(image.astype(np.float32), depth, [100., 0., 10., 0., 100., 10.], tf)
    assert res_u8 == pytest.approx(res_f32)


def test_obstacles_skips_when_pending_cloud_exists():
    node = SimpleNamespace(
        pending_cloud=object(),
        publish_cloud=Mock(),
        _grid_key=None,
        _uv_norm=None,
        k=(100., 0., 10., 0., 100., 10.),
    )
    Detector.obstacles(node, np.zeros((16, 16, 3), np.uint8), np.ones((16, 16), np.float32), Mock())
    node.publish_cloud.assert_called_once()
    assert node._grid_key is None


def test_obstacles_ignores_nonfinite_depth_without_mutating_input(monkeypatch):
    node = SimpleNamespace(
        pending_cloud=None,
        publish_cloud=Mock(),
        _grid_key=None,
        _uv_norm=None,
        k=(100., 0., 0., 0., 100., 0.),
    )
    image = np.zeros((8, 8, 3), np.uint8)
    depth = np.zeros((8, 8), np.float32)
    depth[0, 0], depth[0, 4], depth[4, 0], depth[4, 4] = np.nan, np.inf, 0.5, -np.inf
    captured = {}

    def make_cloud(header, points):
        captured['points'] = points
        return object()

    monkeypatch.setattr('mobile_manipulator.object_detector.create_cloud_xyz32', make_cloud)
    with warnings.catch_warnings():
        warnings.simplefilter('error')
        Detector.obstacles(node, image, depth, Mock())

    assert captured['points'].shape == (1, 3)
    assert np.isfinite(captured['points']).all()
    assert np.isnan(depth[0, 0]) and np.isposinf(depth[0, 4]) and np.isneginf(depth[4, 4])
    assert node.pending_cloud is not None


def test_mission_session_lock_name_and_arg_validation():
    long_domain = 'x' * 500
    name = _lock_name(long_domain)
    assert name.startswith('\0mobile_manipulator_')
    assert len(name.encode('utf-8')) <= 101

    assert _validated_launch_args(['gui:=false', 'rviz:=true', 'run_mission:=true']) == [
        'gui:=false', 'rviz:=true', 'run_mission:=true',
    ]
    with pytest.raises(ValueError):
        _validated_launch_args(['gui:=false;rm -rf /'])
    with pytest.raises(ValueError):
        _validated_launch_args(['--insecure-flag'])


def test_backup_falls_back_to_shorter_reverse():
    node = SimpleNamespace(
        backup_distance=-0.32, backup_speed=0.12, stage=Mock(), wait=Mock(),
        reverse=object(), execute=Mock(side_effect=[RuntimeError('Action failed: 714'), None]),
        get_logger=Mock(),
    )
    Mission.leave_platform(node)
    assert [call.args[1].target.x for call in node.execute.call_args_list] == [-0.32, -0.16]
    node.wait.assert_called_once_with(0.5)


def test_backup_skips_turn_when_blocked():
    node = SimpleNamespace(
        backup_distance=-0.32, backup_speed=0.12, stage=Mock(), wait=Mock(),
        reverse=object(), execute=Mock(side_effect=RuntimeError('Action failed: 714')),
        get_logger=Mock(),
    )
    Mission.leave_platform(node)
    assert node.execute.call_count == 2
    node.stage.assert_called_with('Backup skipped: Action failed: 714')


def test_align_requires_imu():
    node = SimpleNamespace(heading=None, imu_time=None)
    with pytest.raises(RuntimeError, match='Missing IMU'):
        Mission.align(node, 0.0)
