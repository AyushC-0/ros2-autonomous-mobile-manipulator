"""A full Gazebo reset starts a new session, a pause keeps the current one."""

from types import SimpleNamespace

from mobile_manipulator.mission_session import WorldReset


def stats(iteration, seconds):
    return SimpleNamespace(iterations=iteration, sim_time=SimpleNamespace(sec=seconds, nsec=0))


def test_pause_play():
    world = WorldReset()
    for i in (0, 0, 500, 500, 500, 1000):
        world.update(stats(i, i // 500))
    assert not world.reset.is_set()


def test_reset_while_paused():
    world = WorldReset()
    world.update(stats(5000, 10))
    world.update(stats(5000, 10))
    world.update(stats(0, 0))
    assert world.reset.is_set()


def test_reset_with_immediate_play():
    world = WorldReset()
    world.update(stats(5000, 10))
    world.update(stats(30, 0))
    world.update(stats(50, 0))
    assert world.reset.is_set()
