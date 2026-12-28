"""Checks the rules of a valid track on the written files, not with the generator's own code."""
from collections import defaultdict
from itertools import groupby
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from racer_sim.track import generate, keeps_apart, parse_seed, sample_spline, write_track

TEMPLATE = Path(__file__).parents[1] / 'worlds' / 'first_track.sdf'
SEEDS = range(100)
THICKNESS = 0.1


class Wall:
    """A box from the SDF, seen from above."""

    def __init__(self, element):
        self.pose = [float(v) for v in element.findtext('pose').split()]
        self.size = [float(v) for v in element.findtext('geometry/box/size').split()]
        self.x, self.y, self.yaw = self.pose[0], self.pose[1], self.pose[5]
        self.half = self.size[0] / 2, self.size[1] / 2
        self.cos, self.sin = math.cos(self.yaw), math.sin(self.yaw)

    def at(self, along, across):
        return (self.x + along * self.cos - across * self.sin,
                self.y + along * self.sin + across * self.cos)

    def distance(self, point):
        dx, dy = point[0] - self.x, point[1] - self.y
        along = max(abs(dx * self.cos + dy * self.sin) - self.half[0], 0)
        across = max(abs(dy * self.cos - dx * self.sin) - self.half[1], 0)
        return math.hypot(along, across)

    def ends(self):
        return self.at(-self.half[0], 0), self.at(self.half[0], 0)

    def directions(self, point):
        """Return the first and last direction in which the box is seen from a point outside."""
        middle = math.atan2(self.y - point[1], self.x - point[0])
        offsets = [
            math.remainder(math.atan2(y - point[1], x - point[0]) - middle, 2 * math.pi)
            for x, y in (self.at(a * self.half[0], b * self.half[1])
                         for a in (-1, 1) for b in (-1, 1))]
        return middle + min(offsets), middle + max(offsets)


class Output:
    """The files of one track, and for every wall its side and its place along the centreline."""

    def __init__(self, seed, directory):
        _, path = write_track(seed, TEMPLATE, directory)
        self.seed = seed
        self.world = ET.parse(path).find('world')
        self.data = json.loads(path.with_suffix('.json').read_text())
        self.width = self.data['width']
        self.line = self.data['centreline']
        self.steps = [math.dist(p, q) for p, q in zip(self.line, self.line[1:] + self.line[:1])]
        self.length = sum(self.steps)
        self.tightest = self.width / 2 + 0.3
        self.pillars = self.data['pillars']
        self.link = self.world.find("model[@name='walls']/link")
        self.walls = [Wall(e) for e in self.link.findall('collision')]
        for wall in self.walls:
            wall.index = min(
                range(len(self.line)), key=lambda i: math.dist(self.line[i], (wall.x, wall.y)))
            (x, y), (nx, ny) = self.line[wall.index], self.point(wall.index + 1)
            wall.is_left = (nx - x) * (wall.y - y) - (ny - y) * (wall.x - x) > 0

    def point(self, i):
        return self.line[i % len(self.line)]

    def turn(self, i, reach):
        """Return the change of direction at a point, measured over reach points each way."""
        (ax, ay), (bx, by), (cx, cy) = self.point(i - reach), self.point(i), self.point(i + reach)
        return math.remainder(
            math.atan2(cy - by, cx - bx) - math.atan2(by - ay, bx - ax), 2 * math.pi)


@pytest.fixture(scope='module')
def tracks(tmp_path_factory):
    directory = tmp_path_factory.mktemp('tracks')
    return [Output(seed, directory) for seed in SEEDS]


def test_same_seed_gives_the_same_bytes(tmp_path):
    contents = []
    for name, seed in (('a', 7), ('b', '7'), ('c', 8)):
        _, path = write_track(seed, TEMPLATE, tmp_path / name)
        assert path.name == f'track_{seed}.sdf'
        contents.append((path.read_bytes(), path.with_suffix('.json').read_bytes()))
    assert contents[0] == contents[1]
    assert contents[0][0] != contents[2][0]
    assert contents[0][1] != contents[2][1]


@pytest.mark.parametrize('seed', ['', '-1', -1, '1.5', 1.5, 'abc', '1 2', None])
def test_rejects_an_invalid_seed(seed, tmp_path):
    with pytest.raises(ValueError, match='whole number'):
        parse_seed(seed)
    with pytest.raises(ValueError, match='whole number'):
        write_track(seed, TEMPLATE, tmp_path)


def test_only_the_track_differs_from_the_template(tracks):
    def rest(world):
        return [ET.canonicalize(ET.tostring(e), strip_text=True)
                for e in world if e.get('name') not in ('walls', 'pillars')]

    template = ET.parse(TEMPLATE).find('world')
    for track in tracks:
        assert track.world.get('name') == 'track'
        assert rest(track.world) == rest(template)
        looks = {e.get('name'): Wall(e) for e in track.link.findall('visual')}
        assert len(looks) == 2 * len(track.walls)
        for element, wall in zip(track.link.findall('collision'), track.walls):
            look = looks[element.get('name') + '_visual']
            strip = looks[element.get('name') + '_strip']
            assert wall.size[1:] == [THICKNESS, 0.5] and wall.pose[2] == 0.25
            assert (look.pose, look.size) == (wall.pose, wall.size)
            assert strip.pose[2] == 0.51 and strip.size == [wall.size[0], THICKNESS, 0.02]


def test_size_and_start(tracks):
    for track in tracks:
        assert track.data['seed'] == track.seed
        assert 1.6 <= track.width <= 2.2, track.seed
        assert 30 <= track.length <= 60, track.seed
        assert track.data['length'] == pytest.approx(track.length, abs=0.01), track.seed
        assert max(track.steps) <= 0.1, track.seed
        x, y, heading = track.data['start']
        assert math.dist((x, y), track.line[0]) < 0.001, track.seed
        (bx, by), (ax, ay) = track.point(-3), track.point(3)
        assert abs(math.remainder(
            math.atan2(ay - by, ax - bx) - heading, 2 * math.pi)) < 0.01, track.seed


def test_starts_in_the_straightest_part(tracks):
    for track in tracks:
        # How much the direction changes over the 3 m around a point.
        turns = [abs(track.turn(i, 4)) / 4 for i in range(len(track.line))]
        around = [sum(turns[(i + k) % len(turns)] for k in range(-30, 31))
                  for i in range(0, len(turns), 4)]
        assert around[0] < min(around) + math.radians(1), track.seed


def test_bends_are_wide_enough(tracks):
    for track in tracks:
        for i in range(len(track.line)):
            a, b, c = track.point(i - 4), track.point(i), track.point(i + 4)
            area = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2
            curvature = 4 * area / (math.dist(a, b) * math.dist(b, c) * math.dist(a, c))
            assert curvature * track.tightest < 1.01, (track.seed, i)


def test_bends_both_ways(tracks):
    laps = []
    for track in tracks:
        # A bend is tighter than 10 m and turns by 30 degrees; a little less allows for rounding.
        turns = [track.turn(i, 4) / 4 for i in range(len(track.line))]
        lap = sum(turns)
        assert abs(lap) == pytest.approx(2 * math.pi, abs=0.01), track.seed
        laps.append(lap > 0)
        straight = track.length / len(track.line) / 9.5
        ways = [0 if abs(turn) < straight else math.copysign(1, turn * lap) for turn in turns]
        first = next(i for i in range(len(ways)) if ways[i - 1] != ways[i])
        order = [(first + k) % len(ways) for k in range(len(ways))]
        bends = [way for way, run in groupby(order, lambda i: ways[i])
                 if abs(sum(turns[i] for i in run)) > math.radians(27)]
        assert bends.count(1) >= 2, track.seed
        assert bends.count(-1) >= 1, track.seed
    assert 0.3 < sum(laps) / len(laps) < 0.7, 'both driving directions should be common'


def test_corridor_has_its_width_everywhere(tracks):
    for track in tracks:
        for point in track.line[::5]:
            for side in (True, False):
                nearest = min(w.distance(point) for w in track.walls if w.is_left == side)
                assert nearest == pytest.approx(track.width / 2, abs=0.02), (track.seed, point)


def test_pillars_leave_a_way_through(tracks):
    for track in tracks:
        assert len(track.pillars) >= 3, track.seed
        places = []
        for x, y, radius in track.pillars:
            assert 0.10 <= radius <= 0.15, track.seed
            gaps = [min(w.distance((x, y)) for w in track.walls if w.is_left == side) - radius
                    for side in (True, False)]
            assert max(gaps) >= 0.73, (track.seed, x, y)  # 0.75 less the walls' tolerance
            assert min(gaps) >= 0.25, (track.seed, x, y)
            places.append(min(
                range(len(track.line)), key=lambda i: math.dist(track.line[i], (x, y))))
        step = track.length / len(track.line)
        stops = [0, *places, len(track.line)]
        assert min(b - a for a, b in zip(stops, stops[1:])) * step >= 3.8, track.seed


def test_pillars_in_the_world_match_the_file(tracks):
    for track in tracks:
        link = track.world.find("model[@name='pillars']/link")
        shapes = [[*map(float, e.findtext('pose').split()[:2]),
                   float(e.findtext('geometry/cylinder/radius'))]
                  for e in link.findall('collision')]
        assert shapes == track.pillars, track.seed


def test_pillars_do_not_change_the_walls():
    for seed in range(10):
        plain, full = generate(seed, pillars=False), generate(seed)
        assert plain.pillars == [] and full.pillars
        assert (plain.walls, plain.start) == (full.walls, full.start)


def test_other_parts_of_the_corridor_are_apart(tracks):
    limit = THICKNESS + 0.2
    for track in tracks:
        # Points on the outside of the walls, 5 cm apart, with their place along the centreline.
        cells = defaultdict(list)
        for wall in track.walls:
            back = max((wall.half[1], -wall.half[1]),
                       key=lambda across: math.dist(wall.at(0, across), track.line[wall.index]))
            count = math.ceil(wall.size[0] / 0.05)
            for k in range(count + 1):
                x, y = wall.at((k / count - 0.5) * wall.size[0], back)
                near = min(range(wall.index - 40, wall.index + 41),
                           key=lambda i: math.dist(track.point(i), (x, y)))
                cells[int(x // limit), int(y // limit)].append((x, y, near))
        step = track.length / len(track.line)
        for (cx, cy), points in cells.items():
            around = [q for i in (-1, 0, 1) for j in (-1, 0, 1)
                      for q in cells.get((cx + i, cy + j), ())]
            for x, y, i in points:
                for u, v, j in around:
                    along = abs(i - j) % len(track.line) * step
                    if min(along, track.length - along) >= math.pi * track.tightest:
                        assert math.dist((x, y), (u, v)) >= limit, (track.seed, i, j)


def test_refuses_parts_that_come_too_close():
    # Two halves joined by a waist. Random tracks hardly ever get this narrow. The control points
    # of the waist may even cross: the smoothed curve does not.
    def dumbbell(waist):
        return [(-3, 2), (-5, 0), (-3, -2), (0, -waist), (3, -2), (5, 0), (3, 2), (0, waist)]

    assert keeps_apart(sample_spline(dumbbell(1.5), 40), 1.6)
    assert not keeps_apart(sample_spline(dumbbell(-0.5), 40), 1.6)


def test_walls_have_no_gaps(tracks):
    for track in tracks:
        # The middle of every box end is inside the next box, so nothing passes between them.
        for wall in track.walls:
            for end in wall.ends():
                assert any(other is not wall and other.distance(end) == 0
                           for other in track.walls), (track.seed, end)
        # From inside the corridor there is a wall in every direction, without exception.
        for point in track.line[::len(track.line) // 10]:
            seen = [wall.directions(point) for wall in track.walls]
            seen = sorted(seen + [(a + 2 * math.pi, b + 2 * math.pi) for a, b in seen])
            reach = 0.0
            for first, last in seen:
                if first > reach:
                    break
                reach = max(reach, last)
            assert reach >= 2 * math.pi, (track.seed, point, math.degrees(reach))
