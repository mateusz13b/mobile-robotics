"""
Judges by the true positions how polite the robot was to people on the way.

The gap is the free space between the robot and a person, both taken as disks.
"""
from dataclasses import dataclass

import numpy as np

ROBOT, PERSON = 0.28, 0.25  # m, radii
CLOSE = 0.5  # m; a smaller gap is too close for comfort
STEPPED_ASIDE, STOPPED = 1, 2  # what the robot made a person do
MOVING = 0.05  # m/s; a robot that stands still bothers nobody by being close
PAUSE = 5.0  # s; what happens again sooner is still the same event
ARRIVED = 0.6  # m from the place of delivery


@dataclass(frozen=True)
class Track:
    """What was where; one row for every moment."""

    time: np.ndarray  # s
    robot: np.ndarray  # x, y in m
    people: np.ndarray  # moment, person; x, y in m and what the robot made them do


@dataclass(frozen=True)
class Verdict:
    """What became of one delivery."""

    delivered: bool
    seconds: float
    closest: float  # m, smallest gap to anybody while moving
    close: float  # s moving with a smaller gap than CLOSE
    touches: int
    aside: int  # times somebody had to step aside for the robot
    stopped: int  # times somebody had to stop because of it


def gaps(track):
    """Return the gap to the nearest person at every moment."""
    away = np.linalg.norm(track.people[:, :, :2] - track.robot[:, None], axis=2)
    return away.min(axis=1) - ROBOT - PERSON


def speeds(track, over=0.2):
    """Return the speed of the robot at every moment, measured over some time."""
    step = max(1, round(over / np.median(np.diff(track.time))))
    before = np.maximum(np.arange(len(track.time)) - step, 0)
    way = np.linalg.norm(track.robot - track.robot[before], axis=1)
    return way / np.maximum(track.time - track.time[before], 1e-3)


def beginnings(time, flags):
    """Return how often a row of flags goes up, a pause of less than PAUSE left out."""
    up = time[np.asarray(flags, bool)]
    return int(len(up) > 0) + int(np.sum(np.diff(up) > PAUSE))


def judge(track, begin, end, place):
    """Return the verdict on the delivery to a place between two times."""
    now = (track.time >= begin) & (track.time <= end)
    part = Track(track.time[now], track.robot[now], track.people[now])
    gap, moving = gaps(part), speeds(part) > MOVING
    step = np.diff(part.time, append=part.time[-1])
    return Verdict(
        bool(np.linalg.norm(part.robot[-1] - np.asarray(place)) < ARRIVED), float(end - begin),
        float(gap[moving].min()) if moving.any() else float('inf'),
        float(step[moving & (gap < CLOSE)].sum()), beginnings(part.time, moving & (gap < 0)),
        *(sum(beginnings(part.time, person >= did) for person in part.people[:, :, 2].T)
          for did in (STEPPED_ASIDE, STOPPED)))
