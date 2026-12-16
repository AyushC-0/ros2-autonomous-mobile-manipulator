"""A full Gazebo reset starts a new session, a pause keeps the current one."""

from types import SimpleNamespace

from mobile_manipulator import mission_session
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


def test_two_running_worlds_are_not_a_reset():
    world = WorldReset()
    for seconds in (3799, 1194, 3800, 1195):
        world.update(stats(500*seconds, seconds))
    assert not world.reset.is_set()


def test_duplicate_domain_and_partition(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', 'test_duplicate')
    monkeypatch.setenv('GZ_PARTITION', 'explicit_test_partition')
    monkeypatch.setattr(mission_session, 'run_session', lambda: mission_session.main())
    assert mission_session.main() == 1
    assert mission_session.os.environ['GZ_PARTITION'] == 'explicit_test_partition'
    # The first call released its lock. The next launch can start normally.
    monkeypatch.setattr(mission_session, 'run_session', lambda: 0)
    monkeypatch.delenv('GZ_PARTITION')
    assert mission_session.main() == 0
    assert mission_session.os.environ['GZ_PARTITION'].startswith('mobile_manipulator_')
