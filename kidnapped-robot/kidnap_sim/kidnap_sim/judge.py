"""
Judges a localization by the true pose: how fast it recovers and whether it is sure but wrong.

A robot has found itself when its estimate stays within 0.5 m and 15 degrees of the truth for 5 s.
The time to that moment, without the 5 s, counts from the kidnapping and may be 60 s at most.
"""
from bisect import bisect_right
from dataclasses import dataclass
import math
from statistics import median

DISTANCE = 0.5  # m
ANGLE = math.radians(15)
HOLD = 5.0  # s
LIMIT = 60.0  # s


@dataclass(frozen=True)
class Stamped:
    time: float
    x: float
    y: float
    heading: float
    sure: bool = True  # whether the localization itself trusts this estimate


@dataclass(frozen=True)
class Verdict:
    """What became of one kidnapping, or of the start without knowing where."""

    recovered: bool
    seconds: float  # until it found itself, infinite if it did not
    error: float  # m, median from then to the end of the episode, infinite if it did not
    sure_but_wrong: float  # s in the episode


def compose(a, b):
    """Return pose b, given in the frame of a, in the frame that a is in."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.remainder(a[2] + b[2], 2 * math.pi))


def judge(truth, estimates, begin, end):
    """
    Return the verdict on the episode from begin to end.

    Every true pose is compared with the last estimate before it: an estimate that stops coming
    gets older and worse, as it would for the robot. Both lists are in order of time.
    """
    times = [e.time for e in estimates]
    found = None  # since when the estimate has been good
    recovered = None
    errors = []  # (time, error)
    wrong = 0.0
    last = begin
    for pose in truth:
        if not begin <= pose.time <= end:
            continue
        i = bisect_right(times, pose.time) - 1
        estimate = estimates[i] if i >= 0 else None
        error = math.dist((pose.x, pose.y), (estimate.x, estimate.y)) if estimate else math.inf
        good = error <= DISTANCE and abs(
            math.remainder(pose.heading - estimate.heading, 2 * math.pi)) <= ANGLE
        if estimate and estimate.sure and not good:
            wrong += pose.time - last
        last = pose.time
        errors.append((pose.time, error))
        if not good:
            found = None
        elif found is None:
            found = pose.time
        if recovered is None and good and pose.time - found >= HOLD:
            recovered = found
    if recovered is None or recovered - begin > LIMIT:
        return Verdict(False, math.inf, math.inf, wrong)
    return Verdict(True, recovered - begin,
                   median(e for t, e in errors if t >= recovered), wrong)
