"""Turns finished runs into an outcome, CSV files and a summary in Markdown."""
import csv
from dataclasses import asdict, dataclass, fields
import math
from pathlib import Path
from statistics import median
from typing import Optional

from racer_sim.race import BLIND, FINISHED, NO_PROGRESS, RaceResult, Sample, TIME_LIMIT

CLEAN = 'clean'
TOUCH = 'touch'
STUCK = 'stuck'
TURNED_BACK = 'turned back'
TOO_SLOW = 'too slow'
NO_RESULT = 'no result'
OUTCOMES = (CLEAN, TOUCH, STUCK, TURNED_BACK, TOO_SLOW, NO_RESULT)
BEHIND = 1.0  # m behind its furthest progress: the robot has turned back

COLUMNS = (
    'seed', 'driver', 'pillars', 'laps_asked', 'laps_finished', 'lap_times_s', 'best_speed_mps',
    'mean_speed_mps', 'touches', 'closest_m', 'gate_slowed_share', 'pose_gap_s',
    'command_gap_s', 'outcome', 'ended', 'attempts')


@dataclass(frozen=True)
class Job:
    """A run to be made."""

    seed: int
    driver: str
    pillars: bool
    laps: int

    @property
    def name(self):
        return f'seed_{self.seed}_{self.driver}'


@dataclass(frozen=True)
class Run:
    """A job that was made; the race is None when nothing came out of it."""

    job: Job
    race: Optional[RaceResult]
    attempts: int = 1

    @property
    def outcome(self):
        return classify(self.race)


def classify(race):
    if race is None:
        return NO_RESULT
    if race.touches:
        return TOUCH
    if race.pose_gap > BLIND:
        return NO_RESULT  # the judge was blind for a while, so nobody knows
    if race.ended == FINISHED:
        return CLEAN
    if race.ended not in (NO_PROGRESS, TIME_LIMIT):
        return NO_RESULT  # the simulation failed, not the robot
    if (race.furthest - race.progress) * race.track_length > BEHIND:
        return TURNED_BACK
    return STUCK if race.ended == NO_PROGRESS else TOO_SLOW


def write_whole(path, write):
    """Write a file so that an interruption leaves the old one or the new one, never a part."""
    part = path.with_name(path.name + '.part')
    with part.open('w', newline='', encoding='utf-8') as file:
        write(file)
    part.replace(path)


def write_results(path, runs):
    def write(file):
        writer = csv.DictWriter(file, COLUMNS, lineterminator='\n')
        writer.writeheader()
        writer.writerows(row(run) for run in runs)
    write_whole(Path(path), write)


def row(run):
    """Return the line of results.csv; what is not known is left out."""
    job, race = run.job, run.race
    values = {
        'seed': job.seed, 'driver': job.driver, 'pillars': str(job.pillars).lower(),
        'laps_asked': job.laps, 'outcome': run.outcome, 'attempts': run.attempts}
    if race:
        values.update({
            'laps_finished': len(race.lap_times),
            'lap_times_s': ' '.join(f'{t:.2f}' for t in race.lap_times),
            'best_speed_mps': number(race.best_speed, 3),
            'mean_speed_mps': number(race.mean_speed, 3),
            'touches': race.touches,
            'closest_m': number(race.closest, 4),
            'gate_slowed_share': number(race.gate_share, 4),
            'pose_gap_s': number(race.pose_gap, 3),
            'command_gap_s': number(race.command_gap, 3),
            'ended': race.ended})
    return values


def number(value, digits):
    return '' if value is None or math.isinf(value) else f'{value:.{digits}f}'


def write_samples(path, samples):
    def write(file):
        writer = csv.writer(file, lineterminator='\n')
        writer.writerow(field.name for field in fields(Sample))
        writer.writerows([f'{v:.4f}' for v in asdict(sample).values()] for sample in samples)
    write_whole(Path(path), write)


def summary(runs):
    """Return a Markdown table with one line per driver."""
    lines = [
        '| Driver | Runs | Clean | Share clean | Other outcomes | Touches '
        '| Speed, median (range) | Closest approach |',
        '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for driver in dict.fromkeys(run.job.driver for run in runs):
        mine = [run for run in runs if run.job.driver == driver]
        races = [run.race for run in mine if run.race]
        outcomes = [run.outcome for run in mine]
        clean = outcomes.count(CLEAN)
        others = ', '.join(
            f'{outcomes.count(o)} {o}' for o in OUTCOMES if o != CLEAN and o in outcomes)
        speeds = [race.mean_speed for race in races if race.ended == FINISHED]
        lines.append(
            f'| {driver} | {len(mine)} | {clean} | {100 * clean / len(mine):.0f}% '
            f'| {others or "-"} | {sum(race.touches for race in races)} | {spread(speeds)} '
            f'| {distance(min((race.closest for race in races), default=math.inf))} |')
    return '\n'.join(lines)


def spread(speeds):
    if not speeds:
        return '-'
    return f'{median(speeds):.2f} m/s ({min(speeds):.2f} to {max(speeds):.2f})'


def distance(metres):
    if math.isinf(metres):
        return '-'
    return f'{100 * metres:.1f} cm' if metres > 0 else 'contact'


def per_track(runs):
    """Return a Markdown table with one line per track and the drivers side by side."""
    drivers = list(dict.fromkeys(run.job.driver for run in runs))
    cells = {(run.job.seed, run.job.driver): cell(run) for run in runs}
    lines = [f'| Seed | {" | ".join(drivers)} |', '| --- |' + ' --- |' * len(drivers)]
    for seed in dict.fromkeys(run.job.seed for run in runs):
        results = ' | '.join(cells.get((seed, driver), 'not run') for driver in drivers)
        lines.append(f'| {seed} | {results} |')
    return '\n'.join(lines)


def cell(run):
    parts = [run.outcome]
    if run.race:
        if run.race.mean_speed:
            parts.append(f'{run.race.mean_speed:.2f} m/s')
        parts.append(distance(run.race.closest))
    if run.attempts > 1:
        parts.append(f'attempt {run.attempts}')
    return ', '.join(parts)


def markdown(runs, asked):
    """Return results.md for the runs made so far out of those asked for."""
    if not runs:
        return 'No run was finished.\n'
    job = runs[0].job
    setup = (f'{job.laps} lap{"s" if job.laps > 1 else ""} per run, '
             f'{"with" if job.pillars else "without"} pillars.')
    if len(runs) < asked:
        setup += f' **Interrupted after {len(runs)} of {asked} runs.**'
    return f"""# Benchmark

{setup}

{summary(runs)}

Speed is the mean of a run along the centreline in simulation time; the summary counts the runs
that finished all laps. Share clean counts all runs, also those without a result.

## Tracks

Outcome, mean speed over the finished laps, closest approach.

{per_track(runs)}
"""
