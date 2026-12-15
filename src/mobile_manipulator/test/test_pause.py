"""Mission deadlines should follow the simulated clock."""

from unittest.mock import Mock

import pytest
import rclpy

from mobile_manipulator.mission_controller import Mission


def test_pause_keeps_processing_callbacks(monkeypatch):
    node = Mock()
    node.sim_time.side_effect = [3.0, 3.0, 3.0, 3.0, 3.5, 4.0]
    spin = Mock()
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    monkeypatch.setattr(rclpy, 'spin_once', spin)
    Mission.wait(node, 1.0)
    assert spin.call_count == 4


def test_action_deadline_after_resume(monkeypatch):
    node, future = Mock(), Mock()
    node.sim_time.side_effect = [5.0, 5.0, 5.0, 5.0, 5.5, 6.0]
    future.done.return_value = False
    spin = Mock()
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', spin)
    with pytest.raises(RuntimeError, match='Request timed out'):
        Mission.result(node, future, 1.0)
    assert spin.call_count == 4
