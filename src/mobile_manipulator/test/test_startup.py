"""Regression cases for a dropped controller-manager response."""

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
