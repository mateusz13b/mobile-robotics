"""Makes the runs of a series, each in a simulation and a process group of its own."""
from collections import deque
from dataclasses import asdict
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

from racer_bench.report import NO_RESULT, Run
from racer_sim.race import RaceResult, Sample, time_limit
from racer_sim.track import LENGTH, parse_seed

FIRST_EXAM_SEED = 1000
# Up to 232 is valid, but the ports of higher ids can already be taken by outgoing connections.
DOMAIN_IDS = range(1, 102)
PAUSE = 'The gate paused'  # how the safety gate reports that it did not run in time
PATIENCE = 8.0  # s to shut down before being killed; Gazebo may need more than 5


def parse_seeds(text, exam=False):
    """Return the seeds of a list such as 0-4,7,12 in this order, each once."""
    seeds = []
    for part in text.split(','):
        first, dash, last = part.strip().partition('-')
        first = parse_seed(first)
        last = parse_seed(last) if dash else first
        if last < first:
            raise ValueError(f'the range {part.strip()} runs backwards')
        if last >= FIRST_EXAM_SEED and not exam:
            raise ValueError(
                f'seeds from {FIRST_EXAM_SEED} up are kept for the final exam; '
                'only --exam allows them')
        seeds += range(first, last + 1)
    return list(dict.fromkeys(seeds))


class DomainIds:
    """Hands out ROS domain ids; one that was given back is used again as late as possible."""

    def __init__(self, avoid=()):
        self._free = deque(i for i in DOMAIN_IDS if i not in avoid)
        self._lock = threading.Lock()

    def take(self):
        with self._lock:
            return self._free.popleft()

    def give_back(self, domain_id):
        with self._lock:
            self._free.append(domain_id)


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


def end_group(group, patience=PATIENCE):
    """End all processes of a group and return only when none is left."""
    send(group, signal.SIGINT)
    kill_at = time.monotonic() + patience
    while group_members(group):
        if time.monotonic() > kill_at:
            send(group, signal.SIGKILL)
            kill_at = time.monotonic() + 1
        time.sleep(0.1)


def send(group, number):
    try:
        os.killpg(group, number)
    except ProcessLookupError:
        pass


class Series:
    """Makes runs, also several at once from different threads."""

    def __init__(self, out):
        self.out = out
        self.stop = threading.Event()
        # Not the domain of the terminal: somebody may be driving there.
        self._domain_ids = DomainIds(avoid={int(os.environ.get('ROS_DOMAIN_ID') or 0)})

    def run(self, job):
        """Make one run, twice if nothing comes out of it; return None if stopped."""
        for attempt in (1, 2):
            race = self._attempt(job, attempt)
            if self.stop.is_set() and race is None:
                return None
            run = Run(job, race, attempt)
            if run.outcome != NO_RESULT:
                break
        return run

    def _attempt(self, job, attempt):
        domain_id = self._domain_ids.take()
        # Everything the run leaves in temporary files goes with this directory.
        with tempfile.TemporaryDirectory(
                prefix='racer_bench_', ignore_cleanup_errors=True) as scratch:
            log, answer = Path(scratch, 'run.log'), Path(scratch, 'result.json')
            env = {
                **os.environ, 'ROS_DOMAIN_ID': str(domain_id),
                'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                'GZ_PARTITION': f'bench_{os.getpid()}_{job.name}_{attempt}',
                'TMPDIR': scratch, 'ROS_LOG_DIR': scratch}
            finished = not self.stop.is_set() and self._race(job, log, answer, env)
            race = read_race(answer) if finished else None
            self._domain_ids.give_back(domain_id)
            if log.exists() and not self.stop.is_set() and (
                    Run(job, race).outcome == NO_RESULT
                    or PAUSE in log.read_text(errors='replace')):
                shutil.copy(log, self.out / f'{job.name}_attempt_{attempt}.log')
            return race

    def _race(self, job, log, answer, env):
        """
        Let a process group of its own race and return only when all of it is gone.

        Tells whether the run ended by itself; what a run writes while it is being ended is void.
        """
        command = [sys.executable, '-m', 'racer_bench.run', json.dumps(asdict(job)), str(answer)]
        with log.open('w') as output:
            process = subprocess.Popen(
                command, env=env, stdin=subprocess.DEVNULL, stdout=output,
                stderr=subprocess.STDOUT, start_new_session=True)
        try:
            # The run watches its own time; this is for one that hangs.
            end = time.monotonic() + 180 + 2 * time_limit(LENGTH[1], job.laps)
            while process.poll() is None and time.monotonic() < end and not self.stop.is_set():
                time.sleep(0.2)
            return process.poll() is not None
        finally:
            end_group(process.pid)
            process.wait()


def write_race(path, race):
    part = path.with_suffix('.part')
    part.write_text(json.dumps(asdict(race)))
    part.replace(path)


def read_race(path):
    """Return the result a run has left, None if there is none."""
    if not path.exists():
        return None
    values = json.loads(path.read_text())
    return RaceResult(**{**values, 'samples': [Sample(**s) for s in values['samples']]})
