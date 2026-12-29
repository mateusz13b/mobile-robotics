from courier_sim.judge import judge, Track
import numpy as np
import pytest


def passing(distance, speed=0.5, did=()):
    """Drive 5 m along x past somebody who stands this far beside the way at x = 2.5."""
    time = np.arange(0, 5 / speed, 0.05)
    robot = np.column_stack([time * speed, np.zeros_like(time)])
    people = np.zeros((len(time), 1, 3))
    people[:, 0, :2] = 2.5, distance
    for begin, end, what in did:
        people[(time >= begin) & (time < end), 0, 2] = what
    return Track(time, robot, people)


def test_far_away_is_polite():
    track = passing(2.0)
    verdict = judge(track, 0, track.time[-1], (5, 0))
    assert verdict.delivered
    assert verdict.closest == pytest.approx(2.0 - 0.53, abs=0.01)
    assert verdict.close == verdict.touches == verdict.aside == verdict.stopped == 0


def test_time_too_close():
    verdict = judge(passing(0.8), 0, 9.95, (5, 0))
    # Closer than 1.03 m between the centres on 2 * sqrt(1.03^2 - 0.8^2) m of the way.
    assert verdict.close == pytest.approx(2 * 0.649 / 0.5, abs=0.15)
    assert verdict.touches == 0


def test_touch_counts_once():
    assert judge(passing(0.4), 0, 9.95, (5, 0)).touches == 1


def test_standing_still_bothers_nobody():
    time = np.arange(0, 5, 0.05)
    track = Track(time, np.zeros((100, 2)), np.full((100, 1, 3), (0.4, 0, 0)))
    verdict = judge(track, 0, 4.95, (5, 0))
    assert not verdict.delivered
    assert verdict.close == verdict.touches == 0


def test_people_who_had_to_make_room():
    # Three stops, but the second follows so soon that it is the same event.
    track = passing(1.5, did=[(0, 1, 2), (2.5, 3, 2), (8.5, 9, 1)])
    verdict = judge(track, 0, 9.95, (5, 0))
    assert verdict.stopped == 1
    assert verdict.aside == 2
