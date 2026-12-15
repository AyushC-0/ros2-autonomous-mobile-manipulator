"""Restart one complete ROS session when Gazebo resets the indoor world."""

import os
import signal
import subprocess
import sys
import threading


class WorldReset:
    """A paused world keeps publishing the same iteration and simulation time."""

    def __init__(self):
        self.previous = None
        self.reset = threading.Event()

    def update(self, stats):
        now = stats.sim_time.sec * 1000000000 + stats.sim_time.nsec
        if self.previous is not None:
            iteration, stamp = self.previous
            if stats.iterations < iteration and now < stamp:
                self.reset.set()
        self.previous = stats.iterations, now


def stop_session(process):
    # Noninteractive launch forwards SIGINT to each child exactly once.
    for sig, timeout in [(signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)]:
        if process.poll() is not None:
            return
        try:
            if sig == signal.SIGINT:
                process.send_signal(sig)
            else:
                os.killpg(process.pid, sig)
            process.wait(timeout=timeout)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue
    raise RuntimeError('Previous simulation did not stop')


def main():
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    from gz.transport13 import Node

    stopping = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopping.set())
    command = ['ros2', 'launch', '-n', 'mobile_manipulator', 'session.launch.yaml', *sys.argv[1:]]
    topic = '/world/indoor/stats'
    transport = Node()
    while not stopping.is_set():
        world = WorldReset()
        transport.subscribe(WorldStatistics, topic, world.update)
        session = subprocess.Popen(command, start_new_session=True)
        try:
            while not stopping.is_set() and not world.reset.wait(0.1):
                if session.poll() is not None:
                    return session.returncode
        finally:
            transport.unsubscribe(topic)
            if world.reset.is_set() and not stopping.is_set():
                print('Gazebo reset detected. Restarting the world and mission.')
                # Let Gazebo finish removing the previous robot and its plugins.
                stopping.wait(1.0)
            stop_session(session)
        if stopping.wait(1.0):
            break


if __name__ == '__main__':
    sys.exit(main())
