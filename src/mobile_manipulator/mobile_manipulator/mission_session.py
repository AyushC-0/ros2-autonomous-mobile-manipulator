"""Restart one complete ROS session when Gazebo resets the indoor world."""

import errno
import os
import signal
import socket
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
            # After Reset, Play can advance a few ticks before the next sample.
            # A jump between two running clocks is not a world reset.
            if stats.iterations < iteration and now < stamp and now < 1000000000:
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
    domain = os.environ.get('ROS_DOMAIN_ID') or '0'
    # Linux releases this abstract socket when the launcher exits, even on a crash.
    with socket.socket(socket.AF_UNIX) as lock:
        try:
            lock.bind(f'\0mobile_manipulator_{os.getuid()}_{domain}')
        except OSError as exc:
            if exc.errno != errno.EADDRINUSE:
                raise
            print(f'Mission already running on ROS domain {domain}. '
                  'Stop it with Ctrl+C in its terminal before launching again.')
            return 1
        # Set the partition before importing Gazebo Transport. The server, GUI,
        # bridge and model queries all inherit the same isolated world.
        if not os.environ.get('GZ_PARTITION'):
            os.environ['GZ_PARTITION'] = f'mobile_manipulator_{os.getpid()}'
        print(f"Gazebo transport: GZ_PARTITION={os.environ['GZ_PARTITION']}")
        return run_session()


def run_session():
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
