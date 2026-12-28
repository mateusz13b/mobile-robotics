"""One run: starts the simulation, judges the race and leaves the result in a file."""
import json
from pathlib import Path
import subprocess
import sys
import time

from racer_bench.report import Job
from racer_bench.series import write_race
from racer_sim.race import follow
from racer_sim.track import generate

START_LIMIT = 60.0  # s of real time until the robot must be on the track


def main():
    job = Job(**json.loads(sys.argv[1]))
    track = generate(job.seed, job.pillars)
    # It stays in this process group, which the series ends as a whole.
    simulation = subprocess.Popen([
        'ros2', 'launch', 'racer_sim', 'race.launch.py', 'headless:=true', f'seed:={job.seed}',
        f'driver:={job.driver}', f'pillars:={str(job.pillars).lower()}'])
    start = time.monotonic()

    def give_up(race):
        if simulation.poll() is not None:
            return 'simulation ended'
        if race.time is None and time.monotonic() > start + START_LIMIT:
            return 'simulation did not start'
        return None

    race = follow(track, job.laps, give_up)
    print(f'{job.name}: {race.ended}', flush=True)
    write_race(Path(sys.argv[2]), race)


if __name__ == '__main__':
    main()
