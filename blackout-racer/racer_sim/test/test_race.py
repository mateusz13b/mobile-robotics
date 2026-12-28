"""Checks how a race is followed, with made-up poses instead of a simulation."""
import math

import pytest
from racer_sim.race import BEFORE, FINISHED, NO_PROGRESS, Race, TIME_LIMIT, time_limit
from racer_sim.track import generate

RATE = 50  # poses per second


@pytest.fixture(scope='module')
def track():
    return generate(7, pillars=False)


def poses(track, first, last, step=1):
    """Yield the poses along the centreline from one of its points to another."""
    line = track.centreline
    for i in range(first, last, step):
        (x, y), (u, v) = line[i % len(line)], line[(i + 1) % len(line)]
        yield x, y, math.atan2(v - y, u - x)


def drive(race, way, start=1.0):
    now = start
    for pose in way:
        race.on_pose(*pose, 2.5, now)
        now += 1 / RATE
        if race.ending():
            break
    return race.ending()


def test_clean_laps(track):
    race = Race(track, 2)
    race.on_request(2.0, 0.1)
    race.on_command(2.0, 0.1)
    race.on_command(1.0, 0.1)
    assert race.ending() is None
    assert drive(race, poses(track, 0, 3 * len(track.centreline))) == FINISHED
    result = race.result(FINISHED)
    assert len(result.lap_times) == 2 and result.touches == 0
    assert result.mean_speed == pytest.approx(2.5, rel=0.01)
    assert result.gate_share == 0.5
    assert result.samples[-1].time - result.samples[0].time == pytest.approx(BEFORE, abs=0.05)


def test_robot_that_stops(track):
    race = Race(track, 1)
    way = [*poses(track, 0, 100)]
    assert drive(race, way + 1000 * way[-1:]) == NO_PROGRESS
    result = race.result(NO_PROGRESS)
    assert result.best_speed is None and result.mean_speed is None
    assert result.samples[-1].time == pytest.approx(1 + 99 / RATE + 10, abs=0.05)


def test_robot_that_turns_back(track):
    race = Race(track, 1)
    way = [*poses(track, 0, 200), *poses(track, 200, 100, -1)]
    assert drive(race, way + 1000 * way[-1:]) == NO_PROGRESS
    result = race.result(NO_PROGRESS)
    assert (result.furthest - result.progress) * track.length == pytest.approx(5, abs=0.2)


def test_measures_the_gaps(track):
    race = Race(track, 1)
    way = [*poses(track, 0, 100)]
    now = 1.0
    for i, pose in enumerate(way):
        now += 0.3 if i == 50 else 0.02
        race.on_pose(*pose, 2.5, now)
        if not 70 < i < 80:
            race.on_command(2.5, 0.0)
    result = race.result(NO_PROGRESS)
    assert result.pose_gap == pytest.approx(0.3)
    assert result.command_gap == pytest.approx(0.3)  # while there were no poses either

    race = Race(track, 1)
    for i, pose in enumerate(way):
        race.on_pose(*pose, 2.5, 1 + i / RATE)
        if not 70 < i < 80:
            race.on_command(2.5, 0.0)
    result = race.result(NO_PROGRESS)
    assert result.pose_gap == pytest.approx(0.02)
    assert result.command_gap == pytest.approx(0.2)


def test_time_limit(track):
    race = Race(track, 1)
    race.on_pose(*next(poses(track, 0, 1)), 0.0, time_limit(track.length, 1))
    assert race.ending() == TIME_LIMIT


def test_keeps_the_samples_around_the_first_touch(track, capsys):
    race = Race(track, 1)
    way = [pose for pose in poses(track, 0, 200) for _ in range(5)]  # 20 s
    x, y, heading = way[-1]
    sideways = [(x - 0.01 * i * math.sin(heading), y + 0.01 * i * math.cos(heading), heading)
                for i in range(100)]
    drive(race, way + sideways + 200 * way[-1:] + sideways)
    result = race.result(NO_PROGRESS)
    assert result.touches == 2 and result.closest < 0
    touch = next(s.time for s in result.samples if s.clearance <= 0)
    assert touch - result.samples[0].time == pytest.approx(BEFORE, abs=0.05)
    assert result.samples[-1].time - touch == pytest.approx(2, abs=0.05)
    printed = capsys.readouterr().out.split('TOUCH\n')[1:]
    assert [len(part.splitlines()) for part in printed] == [50, 50]
    assert printed[0] != printed[1]
