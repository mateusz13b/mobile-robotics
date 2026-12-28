import csv
import math

import pytest
from racer_bench.report import (
    classify, Job, markdown, per_track, Run, summary, write_results, write_samples)
from racer_sim.race import FINISHED, NO_PROGRESS, RaceResult, Sample, TIME_LIMIT, TOO_LONG


def race(lap_times=(), ended=NO_PROGRESS, **changes):
    values = {
        'track_length': 40.0, 'lap_times': list(lap_times), 'touches': 0, 'closest': 0.074,
        'checked': 200, 'slowed': 30, 'progress': 0.5, 'furthest': 0.5, 'ended': ended,
        'pose_gap': 0.02, 'command_gap': 0.04, 'samples': []}
    return RaceResult(**{**values, **changes})


def run(seed, driver, result, attempts=1):
    return Run(Job(seed, driver, True, 2), result, attempts)


CLEAN_RUN = run(3, 'gap', race([20.0, 16.0], FINISHED))
STUCK_RUN = run(3, 'wall', race(closest=0.052))
TOUCH_RUN = run(4, 'gap', race([25.0, 25.0], FINISHED, touches=2, closest=-0.01))
FAILED_RUN = run(4, 'wall', None, attempts=2)
RUNS = [CLEAN_RUN, STUCK_RUN, TOUCH_RUN, FAILED_RUN]


@pytest.mark.parametrize('result, outcome', [
    (race([20.0, 20.0], FINISHED), 'clean'),
    (race([20.0, 20.0], FINISHED, touches=1), 'touch'),
    (race(touches=1), 'touch'),
    (race(ended='simulation ended', touches=1), 'touch'),
    (race(), 'stuck'),
    (race(progress=0.48), 'stuck'),  # 0.8 m back
    (race(progress=0.45), 'turned back'),  # 2 m back
    (race(ended=TIME_LIMIT), 'too slow'),
    (race(ended=TOO_LONG), 'no result'),
    (race([20.0, 20.0], FINISHED, pose_gap=0.2), 'no result'),  # a touch may have been missed
    (race([20.0, 20.0], FINISHED, pose_gap=0.2, touches=1), 'touch'),
    (race(ended='simulation ended'), 'no result'),
    (None, 'no result'),
])
def test_outcome(result, outcome):
    assert classify(result) == outcome


def test_results_file(tmp_path):
    path = tmp_path / 'results.csv'
    write_results(path, RUNS)
    with path.open() as file:
        clean, stuck, touch, failed = csv.DictReader(file)
    assert clean == {
        'seed': '3', 'driver': 'gap', 'pillars': 'true', 'laps_asked': '2', 'laps_finished': '2',
        'lap_times_s': '20.00 16.00', 'best_speed_mps': '2.500', 'mean_speed_mps': '2.222',
        'touches': '0', 'closest_m': '0.0740', 'gate_slowed_share': '0.1500', 'pose_gap_s': '0.020',
        'command_gap_s': '0.040', 'outcome': 'clean', 'ended': 'finished', 'attempts': '1'}
    assert (stuck['outcome'], stuck['laps_finished'], stuck['mean_speed_mps']) == ('stuck', '0', '')
    assert (touch['outcome'], touch['touches'], touch['closest_m']) == ('touch', '2', '-0.0100')
    assert (failed['outcome'], failed['attempts'], failed['touches']) == ('no result', '2', '')
    assert list(tmp_path.iterdir()) == [path]


def test_race_that_never_began(tmp_path):
    result = race(ended='simulation did not start', closest=math.inf, checked=0, slowed=0)
    write_results(tmp_path / 'results.csv', [run(3, 'gap', result)])
    line = (tmp_path / 'results.csv').read_text().splitlines()[1]
    assert line == '3,gap,true,2,0,,,,0,,,0.020,0.040,no result,simulation did not start,1'


def test_samples_file(tmp_path):
    write_samples(tmp_path / 'run.csv', [Sample(*range(11))])
    header, line = (tmp_path / 'run.csv').read_text().splitlines()
    assert header == ('time,x,y,heading,speed,requested,requested_turn,sent,sent_turn,'
                      'clearance,closest')
    assert line.startswith('0.0000,1.0000,') and line.endswith(',10.0000')


def test_summary():
    gap, wall = summary(RUNS).splitlines()[2:]
    assert gap == '| gap | 2 | 1 | 50% | 1 touch | 2 | 1.91 m/s (1.60 to 2.22) | contact |'
    assert wall == '| wall | 2 | 0 | 0% | 1 stuck, 1 no result | 0 | - | 5.2 cm |'


def test_tracks():
    assert per_track(RUNS).splitlines() == [
        '| Seed | gap | wall |',
        '| --- | --- | --- |',
        '| 3 | clean, 2.22 m/s, 7.4 cm | stuck, 5.2 cm |',
        '| 4 | touch, 1.60 m/s, contact | no result, attempt 2 |']
    assert per_track(RUNS[:3]).splitlines()[-1] == '| 4 | touch, 1.60 m/s, contact | not run |'


def test_report_tells_about_an_interruption():
    assert 'Interrupted' not in markdown(RUNS, 4)
    assert 'Interrupted after 3 of 4 runs' in markdown(RUNS[:3], 4)
    assert markdown([], 4) == 'No run was finished.\n'
