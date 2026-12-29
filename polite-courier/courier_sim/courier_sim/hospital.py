"""
Random hospitals with people: the same seed always gives the same hospital and the same people.

Two corridors with rooms on both sides, joined by two passages, so there are many corners behind
which nobody can be seen. Some people walk around the corridors, others go from room to room.

Seeds 0 to 999 are for tuning. Seeds 3000 to 3019 are the final exam: do not look at them or drive
in them while tuning.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

from kidnap_sim.building import CELL, cells, cover, parse_seed, reachable_from, Rect
import numpy as np

EXAM = range(3000, 3020)
WALL = cells(0.1)
WIDTH = cells(20), cells(24)  # of the hospital inside
ROOM_WIDTH = cells(3.2), cells(5.0)
ROOM_DEPTH = cells(3.8), cells(4.4)
CORRIDOR = cells(2.4), cells(2.8)
PASSAGE = cells(2.0), cells(2.4)
DOOR = cells(1.2)
DELIVERIES = 5
LANE = 0.45  # m; people keep this far to the right of the middle of a corridor
SOLID, FREE = True, False

FUEL = 'https://fuel.gazebosim.org/1.0'


@dataclass(frozen=True)
class Kind:
    """Something from Gazebo Fuel; its box is what the robot must not touch."""

    model: str
    box: tuple  # x0, y0, x1, y1 in m, from the origin of the model


BEDS = (Kind('MalePatientBed', (-1.0, -0.55, 1.15, 0.55)),
        Kind('ElderLadyPatient', (-1.0, -0.55, 1.15, 0.55)))
BESIDE = Kind('BedsideTable2', (-0.25, -0.25, 0.25, 0.25))
STANDING = (Kind('IVStand', (-0.3, -0.3, 0.3, 0.3)),
            Kind('BPCart', (-0.3, -0.3, 0.3, 0.45)),
            Kind('PatientWheelChair', (-0.6, -0.35, 0.6, 0.35)))
IN_CORRIDOR = Kind('ScrubsTrolley', (-0.45, -0.2, 0.4, 0.25))  # narrow enough to walk past


@dataclass(frozen=True)
class Look:
    """A walking person from Gazebo Fuel."""

    mesh: str
    cycle: float  # s of the animation


LOOKS = (
    Look('luca/models/nursefemalewalk/1/files/meshes/NurseFemaleWalk.dae', 1.125),
    Look('luca/models/doctorfemalewalk/1/files/meshes/DoctorFemaleWalk.dae', 1.208),
    Look('luca/models/opscrubswalk/1/files/meshes/OpScrubsWalk.dae', 1.125),
    Look('wang/models/male visitor/1/files/meshes/MaleVisitorWalk.dae', 1.125),
    Look('luca/models/patientwalkingcane/1/files/meshes/PatientWalkingCane.dae', 1.583),
)


@dataclass(frozen=True)
class Item:
    kind: Kind
    x: float  # m
    y: float
    turns: int  # quarters of a circle

    @property
    def area(self):
        """Return the cells it covers."""
        x0, y0, x1, y1 = self.kind.box
        for _ in range(self.turns % 4):
            x0, y0, x1, y1 = -y1, x0, -y0, x1
        return Rect(cells(self.x + x0), cells(self.y + y0), cells(self.x + x1), cells(self.y + y1))


@dataclass(frozen=True)
class Room:
    area: Rect
    door: float  # m, the middle of the door
    north: bool  # side of the door
    corridor: int

    @property
    def wall(self):
        """Return the y of the wall with the door, in m."""
        return (self.area.y1 if self.north else self.area.y0) * CELL

    def inside(self, depth):
        """Return the point this far behind the door."""
        return self.door, self.wall - (depth if self.north else -depth)


@dataclass(frozen=True)
class Person:
    name: str
    look: Look
    speed: float  # m/s
    route: tuple  # x, y, s to stay there; after the last point comes the first
    delay: float  # s before the first step


@dataclass(frozen=True)
class Hospital:
    """All positions are in metres from the lower left corner."""

    seed: int
    solid: np.ndarray  # walls and furniture, indexed by y and x, y upwards
    items: tuple
    rooms: tuple
    corridors: tuple  # y of their middles
    people: tuple
    start: tuple  # x, y, heading
    deliveries: tuple  # x, y, heading of every place in turn

    @property
    def size(self):
        rows, columns = self.solid.shape
        return columns * CELL, rows * CELL


def generate(seed):
    """Return the hospital of a seed."""
    seed = parse_seed(seed)
    rng = random.Random(f'hospital {seed}')
    while True:
        hospital = draw(rng, seed)
        if hospital:
            return hospital


def split(rng, width, passages=()):
    """Return the widths of the rooms of a row and None for every passage, from west to east."""
    count = len(passages)
    inside = width - sum(passages) - 2 * count * WALL
    while True:
        rooms = [rng.randint(*ROOM_WIDTH) for _ in range(rng.randint(3, 6))]
        left = inside - sum(rooms) - (len(rooms) - 1 - count) * WALL
        rooms[rng.randrange(len(rooms))] += left
        if len(rooms) > count and all(ROOM_WIDTH[0] <= r <= ROOM_WIDTH[1] for r in rooms):
            break
    if not count:
        return rooms
    # One passage near the west end, one near the east end.
    return [rooms[0], None, *rooms[1:-1], None, rooms[-1]]


def draw(rng, seed):
    """Return a hospital, None if the robot cannot get everywhere it has to."""
    width = rng.randint(*WIDTH)
    depths = [rng.randint(*ROOM_DEPTH) for _ in range(3)]
    corridors = [rng.randint(*CORRIDOR) for _ in range(2)]
    heights = [depths[0], corridors[0], depths[1], corridors[1], depths[2]]
    bottoms = [WALL + sum(heights[:i]) + i * WALL for i in range(5)]
    solid = np.full((sum(heights) + 6 * WALL, width + 2 * WALL), SOLID)

    def fill(rect, value=FREE):
        solid[rect.y0:rect.y1, rect.x0:rect.x1] = value

    for i in (1, 3):
        fill(Rect(WALL, bottoms[i], WALL + width, bottoms[i] + heights[i]))
    middles = [(bottoms[i] + heights[i] / 2) * CELL for i in (1, 3)]

    rooms, passages = [], []
    for i in (0, 2, 4):
        wide = [rng.randint(*PASSAGE) for _ in range(2)] if i == 2 else []
        x = WALL
        for part in split(rng, width, wide):
            if part is None:
                part = wide.pop(0)
                fill(Rect(x, bottoms[i] - WALL, x + part, bottoms[i] + heights[i] + WALL))
                passages.append((x + part / 2) * CELL)
            else:
                area = Rect(x, bottoms[i], x + part, bottoms[i] + heights[i])
                north = i == 0 or (i == 2 and rng.random() < 0.5)
                left = x + rng.randint(cells(0.3), part - DOOR - cells(0.3))
                fill(area)
                fill(Rect(left, area.y1, left + DOOR, area.y1 + WALL) if north else
                     Rect(left, area.y0 - WALL, left + DOOR, area.y0))
                rooms.append(Room(
                    area, (left + DOOR / 2) * CELL, north, 0 if i == 0 or not north and i == 2
                    else 1))
            x += part + WALL

    items = furnish(rng, rooms, middles, corridors, passages, width)
    for item in items:
        fill(item.area, SOLID)

    start = (WALL * CELL + 1.0, middles[0], 0.0)
    reachable = reachable_from((cells(start[1]), cells(start[0])), solid)
    people, visited = draw_people(rng, rooms, middles, passages)
    # Not where people come and stand themselves, or nobody could deliver there.
    places = [(*room.inside(1.1), math.pi / 2 * (-1 if room.north else 1))
              for room in rooms if room not in visited]
    if len(places) < DELIVERIES:
        return None
    if not all(reachable[cells(y), cells(x)] for x, y, _ in places):
        return None
    return Hospital(seed, solid, tuple(items), tuple(rooms), tuple(middles), people, start,
                    tuple(rng.sample(places, DELIVERIES)))


def furnish(rng, rooms, middles, corridors, passages, width):
    """Return the furniture of all rooms and corridors."""
    items = []
    for room in rooms:
        a = room.area
        x0, x1 = a.x0 * CELL, a.x1 * CELL
        far, away = (a.y0 * CELL, 1) if room.north else (a.y1 * CELL, -1)
        # The bed stands with its head at the far wall, on the side away from the door.
        west = room.door > (x0 + x1) / 2
        x = x0 + 0.65 if west else x1 - 0.65
        items.append(Item(rng.choice(BEDS), x, far + away * 1.2, 3 if room.north else 1))
        x += 0.95 if west else -0.95
        items.append(Item(BESIDE, x, far + away * 0.35, 0))
        if x1 - x0 > 3.8 and rng.random() < 0.7:
            x = x1 - 0.7 if west else x0 + 0.7
            items.append(Item(rng.choice(STANDING), x, far + away * 0.7, 0))
    # A trolley here and there along the walls of the corridors, but not in front of a way out.
    for middle, high in zip(middles, corridors):
        ways_out = passages + [r.door for r in rooms if abs(r.wall - middle) < high * CELL]
        for _ in range(rng.randint(1, 2)):
            x = rng.uniform(3.0, width * CELL - 1.0)
            if all(abs(x - way_out) > 1.8 for way_out in ways_out):
                side = rng.choice((-1, 1))
                y = middle + side * (high * CELL / 2 - 0.25)
                items.append(Item(IN_CORRIDOR, x, y, 0 if side < 0 else 2))
    return items


def draw_people(rng, rooms, middles, passages):
    """Return two people who walk around, four who go from room to room, and these rooms."""
    south, north = middles
    west, east = passages
    lane = LANE
    routes = []
    # Counterclockwise on the outside, clockwise on the inside: everybody keeps to the right.
    routes.append([(east + lane, south - lane, 0), (east + lane, north + lane, 0),
                   (west - lane, north + lane, 0), (west - lane, south - lane, 0)])
    routes.append([(east - lane, south + lane, 0), (west + lane, south + lane, 0),
                   (west + lane, north - lane, 0), (east - lane, north - lane, 0)])
    pairs = [(a, b) for a in rooms for b in rooms
             if a.corridor == b.corridor and b.door - a.door > 5.0]
    chosen = rng.sample(pairs, min(4, len(pairs)))
    for a, b in chosen:
        y = middles[a.corridor]
        routes.append([
            (*a.inside(0.9), rng.uniform(2, 8)), (*a.inside(-0.2), 0),
            (a.door + 0.3, y - lane, 0), (b.door - 0.3, y - lane, 0),
            (*b.inside(-0.2), 0), (*b.inside(0.9), rng.uniform(2, 8)), (*b.inside(-0.2), 0),
            (b.door - 0.3, y + lane, 0), (a.door + 0.3, y + lane, 0), (*a.inside(-0.2), 0)])
    looks = rng.sample(LOOKS, len(LOOKS)) + [rng.choice(LOOKS)]
    people = []
    for i, (route, look) in enumerate(zip(routes, looks)):
        turn = rng.randrange(len(route))
        speed = rng.uniform(0.5, 0.7) if 'cane' in look.mesh else rng.uniform(0.8, 1.3)
        people.append(Person(f'person_{i}', look, round(speed, 2), tuple(
            tuple(round(v, 3) for v in p) for p in route[turn:] + route[:turn]),
            round(rng.uniform(0, 3), 2)))
    return tuple(people), [room for pair in chosen for room in pair]


WALL_HEIGHT = 2.4
WALL_COLOUR, STRIP_COLOUR = (0.86, 0.89, 0.90), (0.25, 0.60, 0.62)
STRIP = 0.95, 0.12  # m, height of its middle and of itself


def box(name, rect, z, height, colour, grow=0.0, solid=True):
    """Return a box over some cells as SDF."""
    x, y = (rect.x0 + rect.x1) / 2 * CELL, (rect.y0 + rect.y1) / 2 * CELL
    wide, deep = (rect.x1 - rect.x0) * CELL + grow, (rect.y1 - rect.y0) * CELL + grow
    shape = (f'<pose>{x:.4f} {y:.4f} {z} 0 0 0</pose><geometry><box>'
             f'<size>{wide:.4f} {deep:.4f} {height}</size></box></geometry>')
    paint = '{} {} {} 1'.format(*colour)
    parts = [f'<visual name="{name}_visual">{shape}<material><ambient>{paint}</ambient>'
             f'<diffuse>{paint}</diffuse></material></visual>']
    if solid:
        parts.append(f'<collision name="{name}">{shape}</collision>')
    return ''.join(parts)


def world(hospital, template, rate, ceiling=False):
    """Return the SDF of the hospital with its furniture and people."""
    sdf = ET.parse(template)
    root = sdf.find('world')
    root.find('physics/real_time_factor').text = str(rate)
    walls = hospital.solid.copy()
    for item in hospital.items:
        a = item.area
        walls[a.y0:a.y1, a.x0:a.x1] = FREE
    parts = []
    for i, rect in enumerate(cover(walls)):
        parts.append(box(f'wall_{i}', rect, WALL_HEIGHT / 2, WALL_HEIGHT, WALL_COLOUR))
        parts.append(box(f'strip_{i}', rect, STRIP[0], STRIP[1], STRIP_COLOUR, 0.01, False))
    root.append(ET.fromstring('<model name="walls"><static>true</static><link name="link">'
                              f'{"".join(parts)}</link></model>'))
    if ceiling:
        rows, columns = hospital.solid.shape
        parts = [box('panel', Rect(0, 0, columns, rows), WALL_HEIGHT + 0.03, 0.02,
                     (0.95, 0.96, 0.96), solid=False)]
        for i, middle in enumerate(hospital.corridors):
            for j in range(cells(1.5), columns - cells(1.5), cells(3)):
                y = cells(middle)
                parts.append(box(
                    f'lamp_{i}_{j}', Rect(j, y - cells(0.15), j + cells(1.2), y + cells(0.15)),
                    WALL_HEIGHT, 0.04, (1, 1, 1), solid=False).replace(
                        '</material>', '<emissive>1 1 1 1</emissive></material>'))
        root.append(ET.fromstring('<model name="ceiling"><static>true</static>'
                                  f'<link name="link">{"".join(parts)}</link></model>'))
    # The lidar would look through between the wheels of a bed, so all furniture gets a plinth.
    parts = [box(f'plinth_{i}', item.area, 0.15, 0.3, (0.55, 0.57, 0.6), -0.1)
             for i, item in enumerate(hospital.items)]
    root.append(ET.fromstring('<model name="plinths"><static>true</static><link name="link">'
                              f'{"".join(parts)}</link></model>'))
    for i, item in enumerate(hospital.items):
        root.append(ET.fromstring(
            f'<include><name>item_{i}</name><static>true</static>'
            f'<pose>{item.x:.3f} {item.y:.3f} 0 0 0 {item.turns * math.pi / 2:.4f}</pose>'
            f'<uri>{FUEL}/OpenRobotics/models/{item.kind.model}</uri></include>'))
    system = ['<robot>rover</robot>']
    for person in hospital.people:
        mesh = f'<filename>{FUEL}/{person.look.mesh}</filename>'
        root.append(ET.fromstring(
            f'<actor name="{person.name}"><skin>{mesh}</skin><animation name="walk">{mesh}'
            '<interpolate_x>true</interpolate_x></animation></actor>'))
        points = ''.join(f'<point wait="{wait}">{x} {y}</point>' for x, y, wait in person.route)
        system.append(
            f'<person><name>{person.name}</name><speed>{person.speed}</speed>'
            f'<cycle>{person.look.cycle}</cycle><delay>{person.delay}</delay>{points}</person>')
    root.append(ET.fromstring(
        f'<plugin filename="courier_people" name="courier::People">{"".join(system)}</plugin>'))
    ET.indent(sdf)
    return sdf


def write_hospital(seed, template, directory, rate=1.0, ceiling=False):
    """
    Write the files of a hospital and return it with the path of its world.

    hospital_<seed>.sdf is the world, .yaml with .pgm its exact map for the Nav2 map server.
    """
    hospital = generate(seed)
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f'hospital_{hospital.seed}.sdf'
    world(hospital, template, rate, ceiling).write(path, encoding='utf-8', xml_declaration=True)
    rows, columns = hospital.solid.shape
    pixels = np.where(hospital.solid[::-1], 0, 254).astype(np.uint8)
    path.with_suffix('.pgm').write_bytes(b'P5\n%d %d\n255\n' % (columns, rows) + pixels.tobytes())
    path.with_suffix('.yaml').write_text(
        f'image: {path.stem}.pgm\nmode: trinary\nresolution: {CELL}\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    path.with_suffix('.json').write_text(json.dumps({
        'seed': hospital.seed, 'size': hospital.size, 'start': hospital.start,
        'deliveries': hospital.deliveries,
        'people': {p.name: p.route for p in hospital.people}}) + '\n')
    return hospital, path
