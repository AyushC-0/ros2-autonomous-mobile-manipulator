"""Verify the shortest turn and the stationary rotation limit."""

from math import atan2, radians
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from mobile_manipulator.mission_controller import Mission
from mobile_manipulator.turn_control import TurnGuard, TurnLimitError, angle_error


def test_heading_wrap():
    assert angle_error(radians(-179), radians(179)) == pytest.approx(radians(2))
    assert angle_error(radians(179), radians(-179)) == pytest.approx(radians(-2))


def test_u_turn_allowed_but_not_a_spin():
    guard = TurnGuard(0.)
    for angle in (60, 120, 180, -165):
        guard.update(radians(angle))
    with pytest.raises(TurnLimitError, match='Turn limit'):
        guard.update(radians(-140))


def test_oscillation_at_waypoint():
    guard = TurnGuard(0.)
    for angle in (55, 0, 55):
        guard.update(radians(angle))
    with pytest.raises(TurnLimitError, match='Turn limit'):
        guard.update(0.)


def test_turn_limit_cancels_goal_without_retry(monkeypatch):
    monkeypatch.setattr('rclpy.ok', lambda: True)
    node, handle = Mock(), Mock()
    node.heading = 0.
    node.execute = Mission.execute.__get__(node)
    node.result.side_effect = [handle, TurnLimitError(), None]
    with pytest.raises(TurnLimitError):
        Mission.navigate(node, 3.36, 1.5, 0.)
    node.navigation.send_goal_async.assert_called_once()
    handle.cancel_goal_async.assert_called_once()


def test_progress_starts_a_new_turn():
    guard = TurnGuard(0.)
    for x, angle in [(0., 0), (0., 90), (0., 180), (0.2, 180), (0.2, -90), (0.2, 0)]:
        guard.update(radians(angle), SimpleNamespace(x=x, y=0.))
    assert guard.travel == pytest.approx(radians(180))


def test_aisle_leg_aligns_before_navigation():
    node = Mock()
    node.pose.return_value = (1.01, -0.02, 0.0)
    yaw = atan2(0.35+0.02, 0.8-1.01)
    Mission.transit(node, 0.8, 0.35, 0.05)
    assert node.mock_calls == [call.pose(), call.align(yaw+0.05), call.navigate(0.8, 0.35, yaw)]
