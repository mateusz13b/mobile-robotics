"""
Random buildings: the same seed always gives the same building.

Two corridors with rooms on both sides, joined by a passage. Some rooms are twins: the same size,
door and furniture, so that a lidar inside cannot tell them apart.

Seeds 0 to 999 are for tuning. Seeds 2000 to 2019 are the final exam: do not look at them or drive
in them while tuning.
"""
from collections import deque
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

import numpy as np

CELL = 0.05  # m; everything stands on this grid, so the map is exact
EXAM = range(2000, 2020)
WALL_HEIGHT = 0.5
STRIP_HEIGHT = 0.02
ROBOT_RADIUS = 0.30  # the corners of the robot are 0.28 m from its centre


def cells(metres):
    return round(metres / CELL)


WALL = cells(0.1)
WIDTH = cells(14), cells(20)  # of the building inside
ROOM_WIDTH = cells(2.6), cells(5.5)
ROOM_DEPTH = cells(3.0), cells(4.5)
CORRIDOR = cells(1.5), cells(2.0)
DOOR = cells(0.9), cells(1.1)
DOOR_MARGIN = cells(0.3)  # from the door to the corner of the room
TWINS_CHANCE = 0.6  # for each row of rooms
SOLID, FREE = True, False


@dataclass(frozen=True)
class Rect:
    """A rectangle of cells; the upper bounds are not part of it."""

    x0: int
    y0: int
    x1: int
    y1: int


@dataclass(frozen=True)
class Plan:
    """A room as seen from its door: x to the right along the door's wall, y into the room."""

    width: int
    door: int  # x of the left edge
    door_width: int
    furniture: tuple


@dataclass(frozen=True)
class Space:
    name: str
    kind: str  # room, corridor or passage
    area: Rect


@dataclass(frozen=True)
class Building:
    seed: int
    solid: np.ndarray  # walls and furniture, indexed by y and x, y upwards
    reachable: np.ndarray  # where the centre of the robot can get to
    spaces: list
    twins: list  # pairs of names
    furniture: list
    start: tuple  # x, y, heading

    @property
    def origin(self):
        """Return the position of the lower left corner of the grid; the middle is at 0, 0."""
        rows, columns = self.solid.shape
        return -columns * CELL / 2, -rows * CELL / 2

    def centre_of(self, row, column):
        x, y = self.origin
        return x + (column + 0.5) * CELL, y + (row + 0.5) * CELL

    def cell_at(self, x, y):
        """Return the row and the column of a point."""
        left, bottom = self.origin
        return math.floor((y - bottom) / CELL), math.floor((x - left) / CELL)

    def space_at(self, x, y):
        """Return the name of the room or corridor at a point, None in a wall or a doorway."""
        row, column = self.cell_at(x, y)
        for space in self.spaces:
            a = space.area
            if a.x0 <= column < a.x1 and a.y0 <= row < a.y1:
                return space.name
        return None

    def random_pose(self, rng):
        """Return a pose the robot can drive to: x, y, heading."""
        spots = np.argwhere(self.reachable)
        x, y = self.centre_of(*spots[rng.randrange(len(spots))])
        return float(x), float(y), rng.uniform(-math.pi, math.pi)


def parse_seed(seed):
    text = str(seed)
    # A minus sign is refused because random.Random treats -7 and 7 as the same seed.
    if not (text.isascii() and text.isdecimal()):
        raise ValueError(f'the seed must be a whole number, zero or more, not {text!r}')
    return int(text)


def generate(seed):
    """Return the building of a seed."""
    seed = parse_seed(seed)
    rng = random.Random(seed)
    while True:
        building = draw_building(rng, seed)
        if building:
            return building


def draw_building(rng, seed):
    """Return a building, None if the robot cannot get into all of its rooms."""
    width = rng.randint(*WIDTH)
    depths = [rng.randint(*ROOM_DEPTH) for _ in range(3)]
    corridors = [rng.randint(*CORRIDOR) for _ in range(2)]
    solid = np.full((sum(depths) + sum(corridors) + 6 * WALL, width + 2 * WALL), SOLID)
    spaces, twins, furniture = [], [], []

    def carve(rect):
        solid[rect.y0:rect.y1, rect.x0:rect.x1] = FREE

    def add_space(kind, area):
        name = f'{kind}_{sum(s.kind == kind for s in spaces)}'
        spaces.append(Space(name, kind, area))
        carve(area)
        return name

    # From south to north: rooms, corridor, rooms, corridor, rooms.
    heights = [depths[0], corridors[0], depths[1], corridors[1], depths[2]]
    bottoms = [WALL + sum(heights[:i]) + i * WALL for i in range(5)]
    for i in (1, 3):
        add_space('corridor', Rect(WALL, bottoms[i], WALL + width, bottoms[i] + heights[i]))

    for i in (0, 2, 4):
        bottom, depth = bottoms[i], heights[i]
        middle = i == 2
        plans, pair = draw_row(rng, width, depth, middle)
        names = []
        x = WALL
        for plan in plans:
            area = Rect(x, bottom, x + plan.width, bottom + depth)
            x += plan.width + WALL
            if not plan.door_width:  # the passage between the corridors
                add_space('passage', area)
                carve(replace(area, y0=area.y0 - WALL, y1=area.y1 + WALL))
                names.append(None)
                continue
            names.append(add_space('room', area))
            # The southern rooms open to the north, the northern ones to the south.
            north = i == 0 or (middle and pair is None and rng.random() < 0.5)
            carve(on_plan(area, north, Rect(
                plan.door, -WALL, plan.door + plan.door_width, 0)))
            for piece in plan.furniture:
                furniture.append(on_plan(area, north, piece))
        if pair:
            twins.append((names[pair[0]], names[pair[1]]))

    for piece in furniture:
        solid[piece.y0:piece.y1, piece.x0:piece.x1] = SOLID

    corridor = spaces[0].area
    start = (corridor.y0 + corridor.y1) // 2, corridor.x0 + cells(1.0)
    reachable = reachable_from(start, solid)
    if not all(reachable[s.area.y0:s.area.y1, s.area.x0:s.area.x1].sum() * CELL**2 > 1.0
               for s in spaces):
        return None
    building = Building(seed, solid, reachable, spaces, twins, furniture, ())
    return replace(building, start=(*building.centre_of(*start), 0.0))


def on_plan(area, north, piece):
    """Return where a piece of the plan is in the building; north is the side of the door."""
    if north:
        return Rect(area.x0 + piece.x0, area.y1 - piece.y1, area.x0 + piece.x1, area.y1 - piece.y0)
    return Rect(area.x0 + piece.x0, area.y0 + piece.y0, area.x0 + piece.x1, area.y0 + piece.y1)


def draw_row(rng, width, depth, with_passage):
    """Return the plans of a row from west to east and the places of the twins, None without."""
    passage = rng.randint(*CORRIDOR) if with_passage else 0
    inside = width - (passage + WALL if with_passage else 0)
    while True:
        count = rng.randint(3, 6)
        widths = [rng.randint(*ROOM_WIDTH) for _ in range(count)]
        pair = tuple(sorted(rng.sample(range(count), 2))) if rng.random() < TWINS_CHANCE else None
        if pair:
            widths[pair[1]] = widths[pair[0]]
        # One of the other rooms takes what is left.
        filler = rng.choice([i for i in range(count) if i not in (pair or ())])
        widths[filler] += inside - sum(widths) - (count - 1) * WALL
        if ROOM_WIDTH[0] <= widths[filler] <= ROOM_WIDTH[1]:
            break
    plans = [draw_plan(rng, w, depth) for w in widths]
    if pair:
        plans[pair[1]] = plans[pair[0]]
    if with_passage:
        at = rng.randint(1, count - 1)
        plans.insert(at, Plan(passage, 0, 0, ()))
        pair = pair and tuple(i + (i >= at) for i in pair)
    return plans, pair


def draw_plan(rng, width, depth):
    door_width = rng.randint(*DOOR)
    door = rng.randint(DOOR_MARGIN, width - DOOR_MARGIN - door_width)
    entrance = Rect(door - cells(0.2), 0, door + door_width + cells(0.2), cells(1.0))
    furniture = []
    for _ in range(rng.randint(1, 4)):
        along, deep = rng.randint(cells(0.5), cells(1.4)), rng.randint(cells(0.35), cells(0.6))
        side = rng.choice(('far', 'left', 'right'))
        if side == 'far':
            x = rng.randint(0, width - along)
            piece = Rect(x, depth - deep, x + along, depth)
        else:
            x = 0 if side == 'left' else width - deep
            y = rng.randint(0, depth - along)
            piece = Rect(x, y, x + deep, y + along)
        if not any(overlap(piece, other) for other in (entrance, *furniture)):
            furniture.append(piece)
    return Plan(width, door, door_width, tuple(furniture))


def overlap(a, b):
    return a.x0 < b.x1 and b.x0 < a.x1 and a.y0 < b.y1 and b.y0 < a.y1


def reachable_from(start, solid):
    """Return the cells the centre of the robot can get to from a cell, turning on the way."""
    reach = math.ceil(ROBOT_RADIUS / CELL)
    blocked = np.pad(solid, reach, constant_values=SOLID)
    near = blocked.copy()
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            if math.hypot(dx, dy) * CELL <= ROBOT_RADIUS:
                near |= np.roll(blocked, (dy, dx), (0, 1))
    free = ~near[reach:-reach, reach:-reach]
    reached = np.zeros_like(free)
    if not free[start]:
        return reached
    reached[start] = True
    queue = deque([start])
    while queue:
        row, column = queue.popleft()
        # The walls around the building keep the neighbours inside the grid.
        for cell in ((row + 1, column), (row - 1, column), (row, column + 1), (row, column - 1)):
            if free[cell] and not reached[cell]:
                reached[cell] = True
                queue.append(cell)
    return reached


def cover(solid):
    """Return rectangles that cover all solid cells, each once."""
    left = solid.copy()
    rects = []
    for y, x in np.argwhere(solid):
        if not left[y, x]:
            continue
        row = left[y, x:]
        x1 = x + (len(row) if row.all() else int(np.argmin(row)))
        y1 = y + 1
        while y1 < len(left) and left[y1, x:x1].all():
            y1 += 1
        left[y:y1, x:x1] = False
        rects.append(Rect(int(x), int(y), int(x1), int(y1)))
    return rects


WALL_COLOURS = ((0.62, 0.64, 0.68), (0.10, 0.50, 0.62))
FURNITURE_COLOURS = ((0.55, 0.38, 0.22), (0.45, 0.30, 0.17))


def boxes_model(name, rects, building, colours):
    def shape(kind, label, rect, z, height, colour=None):
        x, y = building.origin
        x += (rect.x0 + rect.x1) / 2 * CELL
        y += (rect.y0 + rect.y1) / 2 * CELL
        width, depth = (rect.x1 - rect.x0) * CELL, (rect.y1 - rect.y0) * CELL
        paint = '{} {} {} 1'.format(*colour) if colour else ''
        material = (f'<material><ambient>{paint}</ambient><diffuse>{paint}</diffuse></material>'
                    if colour else '')
        return (f'<{kind} name="{label}"><pose>{x:.4f} {y:.4f} {z} 0 0 0</pose><geometry><box>'
                f'<size>{width:.4f} {depth:.4f} {height}</size></box></geometry>'
                f'{material}</{kind}>')

    parts = []
    for i, rect in enumerate(rects):
        body = (rect, WALL_HEIGHT / 2, WALL_HEIGHT)
        cap = (rect, WALL_HEIGHT + STRIP_HEIGHT / 2, STRIP_HEIGHT)
        parts += [
            shape('collision', f'{name}_{i}', *body),
            shape('visual', f'{name}_{i}_visual', *body, colours[0]),
            shape('visual', f'{name}_{i}_cap', *cap, colours[1])]
    return ET.fromstring(
        f'<model name="{name}"><static>true</static><link name="link">{"".join(parts)}</link>'
        '</model>')


def write_building(seed, template, directory, rate=1.0):
    """
    Write the files of a building and return it with the path of its world.

    The simulation runs at the given rate, times real time, or as fast as it can.

    building_<seed>.sdf is the template world with the building, .json describes it, and .yaml with
    .pgm is its exact map for the Nav2 map server.
    """
    building = generate(seed)
    sdf = ET.parse(template)
    world = sdf.find('world')
    world.find('physics/real_time_factor').text = str(rate)
    walls = building.solid.copy()
    for piece in building.furniture:
        walls[piece.y0:piece.y1, piece.x0:piece.x1] = FREE
    world.append(boxes_model('walls', cover(walls), building, WALL_COLOURS))
    if building.furniture:
        world.append(boxes_model(
            'furniture', building.furniture, building, FURNITURE_COLOURS))
    ET.indent(sdf)

    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f'building_{building.seed}.sdf'
    sdf.write(path, encoding='utf-8', xml_declaration=True)

    rows, columns = building.solid.shape
    pixels = np.where(building.solid[::-1], 0, 254).astype(np.uint8)
    path.with_suffix('.pgm').write_bytes(b'P5\n%d %d\n255\n' % (columns, rows) + pixels.tobytes())
    x, y = building.origin
    path.with_suffix('.yaml').write_text(
        f'image: {path.stem}.pgm\nmode: trinary\nresolution: {CELL}\n'
        f'origin: [{x:.4f}, {y:.4f}, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.196\n')

    def corners(area):
        return [round(v, 4) for v in (x + area.x0 * CELL, y + area.y0 * CELL,
                                      x + area.x1 * CELL, y + area.y1 * CELL)]

    path.with_suffix('.json').write_text(json.dumps({
        'seed': building.seed,
        'size': [round(columns * CELL, 4), round(rows * CELL, 4)],
        'start': [round(value, 5) for value in building.start],
        'spaces': {s.name: corners(s.area) for s in building.spaces},
        'twins': building.twins,
    }) + '\n')
    return building, path
