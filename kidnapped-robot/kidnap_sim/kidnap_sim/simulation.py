"""Runs launch files in a process group of their own and leaves nothing of it behind."""
import os
from pathlib import Path
import signal
import subprocess
import time

PATIENCE = 8.0  # s to shut down before being killed; Gazebo may need more than 5


def isolate(domain_id):
    """Keep this process and all it starts apart from others; call it before rclpy.init."""
    os.environ.update({
        'ROS_DOMAIN_ID': str(domain_id), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
        'GZ_PARTITION': f'kidnap_{os.getpid()}_{domain_id}'})


class Launch:
    """A running launch file; as a context it ends with all of its processes."""

    def __init__(self, log, package, name, **arguments):
        self._log = open(log, 'w')
        self._process = subprocess.Popen(
            ['ros2', 'launch', package, name, *(f'{k}:={v}' for k, v in arguments.items())],
            stdin=subprocess.DEVNULL, stdout=self._log, stderr=subprocess.STDOUT,
            start_new_session=True)

    @property
    def ended(self):
        return self._process.poll() is not None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        end_group(self._process.pid)
        self._process.wait()
        self._log.close()


def group_members(group):
    """Return the processes of a group that still run."""
    members = []
    for stat in Path('/proc').glob('[0-9]*/stat'):
        try:
            # The name in brackets may contain anything, so read on after it.
            state, _, its_group = stat.read_text().rpartition(')')[2].split()[:3]
        except OSError:
            continue  # it has just ended
        if int(its_group) == group and state not in 'ZX':
            members.append(int(stat.parent.name))
    return members


def end_group(group):
    """End all processes of a group and return only when none is left."""
    number, deadline = signal.SIGINT, time.monotonic() + PATIENCE
    while group_members(group):
        try:
            os.killpg(group, number)
        except ProcessLookupError:
            return
        # A second SIGINT would interrupt the shutdown, so only wait.
        while group_members(group) and time.monotonic() < deadline:
            time.sleep(0.1)
        number, deadline = signal.SIGKILL, time.monotonic() + 1
