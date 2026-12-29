"""Checks the rules of a valid building on the written files, not with the generator's own code."""
from collections import deque
import json
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

from kidnap_sim.building import generate, parse_seed, write_building
import numpy as np
import pytest
import yaml

TEMPLATE = Path(__file__).parents[1] / 'worlds' / 'empty_floor.sdf'
SEEDS = range(40)
RADIUS = 0.28  # of the circle around the robot


class Output:
    """The files of one building."""

    def __init__(self, seed, directory):
        self.building, self.path = write_building(seed, TEMPLATE, directory)
        self.data = json.loads(self.path.with_suffix('.json').read_text())
        self.map = yaml.safe_load(self.path.with_suffix('.yaml').read_text())
        magic, size, depth, pixels = (
            self.path.parent / self.map['image']).read_bytes().split(b'\n', 3)
        assert (magic, depth) == (b'P5', b'255')
        columns, rows = map(int, size.split())
        self.solid = np.frombuffer(pixels, np.uint8).reshape(rows, columns)[::-1] == 0
        self.cell = self.map['resolution']
        self.x, self.y, _ = self.map['origin']
        self.boxes = []
        for collision in ET.parse(self.path).getroot().iterfind(
                'world/model/link/collision'):
            if collision.find('geometry/box') is None:
                continue  # the floor
            x, y = map(float, collision.findtext('pose').split()[:2])
            w, h = map(float, collision.findtext('geometry/box/size').split()[:2])
            self.boxes.append((x - w / 2, y - h / 2, x + w / 2, y + h / 2))

    def cut(self, corners):
        """Return the part of the map between two corners in metres."""
        x0, y0, x1, y1 = corners
        column, row = round((x0 - self.x) / self.cell), round((y0 - self.y) / self.cell)
        return self.solid[row:row + round((y1 - y0) / self.cell),
                          column:column + round((x1 - x0) / self.cell)]


@pytest.fixture(scope='module')
def outputs(tmp_path_factory):
    directory = tmp_path_factory.mktemp('buildings')
    return [Output(seed, directory) for seed in SEEDS]


def test_map_shows_the_world(outputs):
    for output in outputs:
        rows, columns = output.solid.shape
        x = output.x + (np.arange(columns) + 0.5) * output.cell
        y = output.y + (np.arange(rows) + 0.5) * output.cell
        world = np.zeros_like(output.solid)
        for x0, y0, x1, y1 in output.boxes:
            world |= ((y0 < y) & (y < y1))[:, None] & ((x0 < x) & (x < x1))
        assert np.array_equal(world, output.solid), output.path.stem


def test_walls_close_the_building(outputs):
    for output in outputs:
        for edge in (output.solid[0], output.solid[-1], output.solid[:, 0], output.solid[:, -1]):
            assert edge.all()


def test_robot_gets_into_every_space(outputs):
    for output in outputs:
        reach = math.ceil(RADIUS / output.cell)
        free = ~output.solid
        for dy in range(-reach, reach + 1):
            for dx in range(-reach, reach + 1):
                if math.hypot(dx, dy) * output.cell <= RADIUS:
                    free &= ~np.roll(output.solid, (dy, dx), (0, 1))
        x, y, _ = output.data['start']
        start = int((y - output.y) / output.cell), int((x - output.x) / output.cell)
        assert free[start], 'the robot starts in a wall'
        seen, queue = {start}, deque([start])
        while queue:
            row, column = queue.popleft()
            for cell in ((row + 1, column), (row - 1, column),
                         (row, column + 1), (row, column - 1)):
                if free[cell] and cell not in seen:
                    seen.add(cell)
                    queue.append(cell)
        for name, (x0, y0, x1, y1) in output.data['spaces'].items():
            inside = sum(x0 < output.x + (c + 0.5) * output.cell < x1
                         and y0 < output.y + (r + 0.5) * output.cell < y1 for r, c in seen)
            assert inside * output.cell**2 > 1.0, f'{output.path.stem}: {name}'


def test_twins_look_the_same_and_nothing_else_does(outputs):
    twins = 0
    for output in outputs:
        spaces = output.data['spaces']
        pairs = {frozenset(pair) for pair in output.data['twins']}
        twins += len(pairs)

        def look(name):
            # With the walls around the room, so that its door is part of it.
            x0, y0, x1, y1 = spaces[name]
            return output.cut((x0, y0 - 0.1, x1, y1 + 0.1))

        rooms = [name for name in spaces if name.startswith('room')]
        for i, a in enumerate(rooms):
            for b in rooms[:i]:
                assert np.array_equal(look(a), look(b)) == (frozenset((a, b)) in pairs)
    assert twins > len(outputs) / 2


def test_building_is_not_its_own_mirror_image(outputs):
    """A building that looks the same turned around would have no right answer."""
    for output in outputs:
        turned = output.solid[::-1, ::-1]
        assert (turned != output.solid).mean() > 0.02


def test_same_seed_gives_the_same_files(tmp_path):
    for name in ('a', 'b'):
        write_building(7, TEMPLATE, tmp_path / name)
    files = sorted(p.name for p in (tmp_path / 'a').iterdir())
    assert len(files) == 4
    for name in files:
        assert (tmp_path / 'a' / name).read_bytes() == (tmp_path / 'b' / name).read_bytes()


def test_random_poses_are_clear_of_walls():
    building = generate(3)
    rng = random.Random(1)
    rows, columns = np.nonzero(building.solid)
    left, bottom = building.origin
    names = set()
    for _ in range(200):
        x, y, heading = building.random_pose(rng)
        assert -math.pi <= heading <= math.pi
        distance = np.hypot(left + (columns + 0.5) * 0.05 - x, bottom + (rows + 0.5) * 0.05 - y)
        assert distance.min() > RADIUS
        names.add(building.space_at(x, y))
    assert names >= {space.name for space in building.spaces}


@pytest.mark.parametrize('seed', ['-7', '1.5', '', 'x', '٣'])
def test_bad_seed_is_refused(seed):
    with pytest.raises(ValueError):
        parse_seed(seed)
