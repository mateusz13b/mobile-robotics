"""Follows a race on a generated track from outside and tells how it went."""
from collections import deque
from dataclasses import dataclass
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from racer_sim.judge import Judge
import rclpy

SLOWEST = 0.4  # m/s on average
STUCK = 10.0  # s without getting any further
BEFORE = STUCK + 10.0  # s of samples kept before the end or the first touch
AFTER = 2.0  # s of samples kept after the first touch

# Why a race ended.
FINISHED = 'finished'
NO_PROGRESS = 'no progress'
TIME_LIMIT = 'time limit'
TOO_LONG = 'simulation took too long'

BLIND = 0.1  # s without a pose, 30 cm at full speed: a touch may have been missed


@dataclass(frozen=True)
class Sample:
    """The robot at one moment, in metres, seconds and radians."""

    time: float
    x: float
    y: float
    heading: float
    speed: float
    requested: float
    requested_turn: float
    sent: float
    sent_turn: float
    clearance: float  # now
    closest: float  # so far

    def __str__(self):
        return (f'{self.time:.2f} at {self.x:.2f} {self.y:.2f} v={self.speed:.2f} '
                f'requested={self.requested:.2f} sent={self.sent:.2f} '
                f'closest={self.closest * 100:.1f} cm')


@dataclass(frozen=True)
class RaceResult:
    track_length: float
    lap_times: list
    touches: int
    closest: float
    checked: int  # commands forward that the gate checked
    slowed: int  # and how many of them it slowed down
    progress: float  # laps
    furthest: float  # laps
    ended: str
    pose_gap: float  # s, the longest without a pose while driving
    command_gap: float  # s, the longest without a command to the motors while driving
    samples: list  # up to the first touch and shortly after it, otherwise up to the end

    @property
    def best_speed(self):
        """Return the speed along the centreline in the fastest lap, None without a lap."""
        return self.track_length / min(self.lap_times) if self.lap_times else None

    @property
    def mean_speed(self):
        """Return the speed along the centreline over all finished laps, None without a lap."""
        laps = self.lap_times
        return self.track_length * len(laps) / sum(laps) if laps else None

    @property
    def gate_share(self):
        return self.slowed / self.checked if self.checked else None


def time_limit(length, laps):
    """Return the simulation time a race may take."""
    return 10 + laps * length / SLOWEST


class Race:
    """One race in progress: takes in poses and commands, knows when it is over."""

    def __init__(self, track, laps):
        self.track = track
        self.laps = laps
        self.judge = Judge(track)
        self.time = None  # of the simulation, None until the robot is there
        self._limit = time_limit(track.length, laps)
        self._request = self._sent = (0.0, 0.0)
        self._checked = self._slowed = 0
        self._furthest = 0
        self._pose_gap = self._command_gap = 0.0
        self._commanded = None  # time of the last command to the motors
        self._moved = 0.0  # when the robot last got further
        self._last_second = deque(maxlen=50)  # printed at a touch, to see how it came about
        self._samples = deque()
        self._touched = None  # when the robot first touched something

    def on_pose(self, x, y, heading, speed, now):
        if self.time is None:
            self._moved = now
        elif abs(speed) > 0.1:
            self._pose_gap = max(self._pose_gap, now - self.time)
            if self._commanded is not None:
                self._command_gap = max(self._command_gap, now - self._commanded)
        self.time = now
        touches = self.judge.touches
        self.judge.update(x, y, heading, now)
        sample = Sample(now, x, y, heading, speed, *self._request, *self._sent,
                        self.judge.clearance, self.judge.closest)
        self._last_second.append(sample)
        if self._touched is None:
            while self._samples and self._samples[0].time < now - BEFORE:
                self._samples.popleft()
        if self._touched is None or now <= self._touched + AFTER:
            self._samples.append(sample)
        if self.judge.touches > touches:
            self._touched = self._touched or now
            print('TOUCH', *self._last_second, sep='\n', flush=True)
        if self.judge.progress > self._furthest:
            self._furthest, self._moved = self.judge.progress, now

    def on_request(self, speed, turn):
        self._request = speed, turn

    def on_command(self, speed, turn):
        self._sent = speed, turn
        self._commanded = self.time
        if self._request[0] > 0:
            self._checked += 1
            self._slowed += speed < 0.9 * self._request[0]

    def ending(self):
        """Return why the race is over, None while it is not."""
        if len(self.judge.lap_times) >= self.laps:
            return FINISHED
        if self.time is None:
            return None
        if self.time >= self._limit:
            return TIME_LIMIT
        return NO_PROGRESS if self.time - self._moved >= STUCK else None

    def result(self, ended):
        count = len(self.track.centreline)
        return RaceResult(
            self.track.length, self.judge.lap_times, self.judge.touches, self.judge.closest,
            self._checked, self._slowed, self.judge.progress / count, self._furthest / count,
            ended, self._pose_gap, self._command_gap, list(self._samples))


def follow(track, laps, give_up=lambda race: None):
    """
    Watch the race that runs in this ROS domain until it is over and return its result.

    give_up is asked all the time and ends the race early by returning a reason.
    """
    race = Race(track, laps)

    def on_truth(message):
        q, p = message.pose.pose.orientation, message.pose.pose.position
        stamp = message.header.stamp
        race.on_pose(p.x, p.y, 2 * math.atan2(q.z, q.w), message.twist.twist.linear.x,
                     stamp.sec + stamp.nanosec * 1e-9)

    rclpy.init()
    node = rclpy.create_node('race_judge')
    node.create_subscription(Odometry, 'ground_truth', on_truth, 50)
    node.create_subscription(
        Twist, 'cmd_vel_request', lambda m: race.on_request(m.linear.x, m.angular.z), 10)
    node.create_subscription(
        Twist, 'cmd_vel', lambda m: race.on_command(m.linear.x, m.angular.z), 10)

    end = time.monotonic() + 40 + 2 * time_limit(track.length, laps)
    ended = None
    while not ended:
        rclpy.spin_once(node, timeout_sec=0.1)
        ended = race.ending() or give_up(race) or (time.monotonic() > end and TOO_LONG)
    node.destroy_node()
    rclpy.shutdown()
    return race.result(ended)
