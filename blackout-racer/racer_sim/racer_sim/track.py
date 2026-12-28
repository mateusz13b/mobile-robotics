"""
Random walled tracks: the same seed always gives the same track.

Seeds 0 to 999 are for tuning. Seeds 1000 to 1019 are the final exam: do not look at them or drive
them while tuning a driver.
"""
from bisect import bisect_right
from dataclasses import dataclass
from itertools import accumulate, groupby
import json
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

WIDTH = (1.6, 2.2)
LENGTH = (30.0, 60.0)
WALL_THICKNESS = 0.1
WALL_HEIGHT = 0.5
STRIP_HEIGHT = 0.02
RADIUS_MARGIN = 0.3  # the tightest centreline radius is half the width plus this
MIN_GAP = WALL_THICKNESS + 0.2  # between the walls of two different parts of the corridor
MIN_BEND = math.radians(30)  # a smaller change of direction does not count as a bend
STRAIGHT_RADIUS = 10.0  # a gentler curve counts as straight
STEP = 0.05  # between centreline points
START_STRETCH = 3.0  # the start is in the middle of the straightest stretch of this length
# The limit is 1.5 cm; the rest covers the curve between two centreline points.
WALL_TOLERANCE = 0.014
PILLAR_RADIUS = (0.10, 0.15)
PILLAR_SPACING = (4.0, 7.0)  # along the centreline, also from the start
PILLAR_OFFSET = 0.35  # the furthest a pillar stands from the centreline
MIN_PASSAGE = 0.75  # on the wider side of a pillar; the robot is 0.38 wide


@dataclass(frozen=True)
class Box:
    """A straight piece of wall: its centre, direction and length."""

    x: float
    y: float
    yaw: float
    length: float


@dataclass(frozen=True)
class Pillar:
    x: float
    y: float
    radius: float


@dataclass(frozen=True)
class Track:
    seed: int
    width: float
    length: float
    start: tuple  # x, y, heading
    centreline: list  # (x, y) in driving direction from the start; the last point joins the first
    walls: list
    pillars: list


@dataclass(frozen=True)
class Sample:
    """A point of the centreline with its heading and curvature, both positive to the left."""

    x: float
    y: float
    heading: float
    curvature: float

    def beside(self, offset):
        """Return the point this far to the left."""
        return self.x - offset * math.sin(self.heading), self.y + offset * math.cos(self.heading)


def parse_seed(seed):
    text = str(seed)
    # A minus sign is refused because random.Random treats -7 and 7 as the same seed.
    if not (text.isascii() and text.isdecimal()):
        raise ValueError(f'the seed must be a whole number, zero or more, not {text!r}')
    return int(text)


def generate(seed, pillars=True):
    """Return the track of a seed; without pillars it has the same walls."""
    seed = parse_seed(seed)
    rng = random.Random(seed)
    while True:
        width = rng.uniform(*WIDTH)
        samples = sample_spline(draw_control_points(rng), rng.uniform(*LENGTH))
        if is_valid(samples, width):
            break
    samples = from_straightest(samples)
    centreline = [(s.x, s.y) for s in samples]
    start = samples[0]
    return Track(
        seed, width, closed_length(centreline), (start.x, start.y, start.heading), centreline,
        build_wall(samples, width, 1) + build_wall(samples, width, -1),
        place_pillars(rng, samples, width) if pillars else [])


def draw_control_points(rng):
    count = rng.randint(8, 14)
    points = []
    for i in range(count):
        angle = 2 * math.pi * (i + rng.uniform(-0.3, 0.3)) / count
        radius = rng.uniform(0.35, 1.0)
        points.append((radius * math.cos(angle), radius * math.sin(angle)))
    return points if rng.random() < 0.5 else points[::-1]


def closed_length(points):
    return sum(math.dist(points[i - 1], points[i]) for i in range(len(points)))


def spline(points, t):
    """Return value, first and second derivative of the closed cubic B-spline for x and for y."""
    i = int(t)
    u = t - i
    near = (points[(i + k) % len(points)] for k in range(4))
    result = []
    for p, q, r, s in zip(*near):
        a, b, c, d = (p + 4 * q + r) / 6, (r - p) / 2, (p + r) / 2 - q, (s - p) / 6 + (q - r) / 2
        result.append(
            (a + u * (b + u * (c + u * d)), b + u * (2 * c + 3 * u * d), 2 * c + 6 * u * d))
    return result


def sample_spline(points, length):
    """Scale the spline to the given length, centre it and return evenly spaced samples."""
    fine = 20
    dense = [tuple(value for value, *_ in spline(points, i / fine))
             for i in range(len(points) * fine)]
    scale = length / closed_length(dense)
    centre = [(min(axis) + max(axis)) / 2 for axis in zip(*dense)]
    points = [((x - centre[0]) * scale, (y - centre[1]) * scale) for x, y in points]

    travelled = list(accumulate(
        (scale * math.dist(dense[i], dense[(i + 1) % len(dense)]) for i in range(len(dense))),
        initial=0.0))
    count = math.ceil(length / STEP)
    samples = []
    for k in range(count):
        s = travelled[-1] * k / count
        i = bisect_right(travelled, s) - 1
        t = (i + (s - travelled[i]) / (travelled[i + 1] - travelled[i])) / fine
        (x, dx, ddx), (y, dy, ddy) = spline(points, t)
        curvature = (dx * ddy - dy * ddx) / math.hypot(dx, dy)**3
        samples.append(Sample(x, y, math.atan2(dy, dx), curvature))
    return samples


def is_valid(samples, width):
    tightest = width / 2 + RADIUS_MARGIN
    if any(abs(s.curvature) * tightest > 1 for s in samples):
        return False
    return has_bends_both_ways(samples) and keeps_apart(samples, width)


def has_bends_both_ways(samples):
    """Check for a left and a right bend besides the one that closes the lap."""
    def way(curvature):
        """Return 1 in a left bend, -1 in a right one and 0 on a straight."""
        return 0 if abs(curvature) * STRAIGHT_RADIUS < 1 else math.copysign(1, curvature)

    curvatures = [s.curvature for s in samples]
    first = next(
        (i for i, c in enumerate(curvatures) if way(c) != way(curvatures[i - 1])), 0)
    runs = groupby(curvatures[first:] + curvatures[:first], way)
    bends = [way for way, run in runs if way and abs(sum(run)) * STEP >= MIN_BEND]
    lap = math.copysign(1, sum(curvatures))
    return bends.count(lap) >= 2 and bends.count(-lap) >= 1


def keeps_apart(samples, width):
    # The walls stray from the exact curve by up to the tolerance on both sides.
    limit = width + 2 * WALL_THICKNESS + MIN_GAP + 3 * WALL_TOLERANCE
    # Up to half a turn of the tightest bend the curvature limit alone keeps the walls apart.
    neighbours = math.pi * (width / 2 + RADIUS_MARGIN)
    every = 4
    points = [(s.x, s.y) for s in samples[::every]]
    skip = math.ceil(neighbours / (every * STEP))
    count = len(points)
    return all(
        math.dist(points[i], points[j]) >= limit
        for i in range(count) for j in range(i + skip, min(count, count + i - skip + 1)))


def from_straightest(samples):
    """Rotate the samples so that the first one is in the middle of the straightest stretch."""
    half = round(START_STRETCH / STEP / 2)
    count = len(samples)
    bend = [abs(s.curvature) for s in samples]
    start = min(range(count), key=lambda i: sum(
        bend[(i + k) % count] for k in range(-half, half + 1)))
    return samples[start:] + samples[:start]


def build_wall(samples, width, side):
    """Cover one edge of the corridor with boxes; side is 1 for the left wall, -1 for the right."""
    corners = wall_corners(samples, side * width / 2)
    count = len(corners)
    yaws = [math.atan2(corners[(i + 1) % count][1] - y, corners[(i + 1) % count][0] - x)
            for i, (x, y) in enumerate(corners)]

    def overlap(i):
        """Return how far the boxes that meet at corner i must reach past it to leave no gap."""
        turn = -side * math.remainder(yaws[i] - yaws[i - 1], 2 * math.pi)
        # The millimetre covers rounding. Only a wall that bends into the corridor needs more.
        return 0.001 + WALL_THICKNESS * math.tan(max(turn, 0) / 2)

    boxes = []
    for i, yaw in enumerate(yaws):
        (x, y), end = corners[i], corners[(i + 1) % count]
        before, after = overlap(i), overlap((i + 1) % count)
        length = math.dist((x, y), end)
        along = (length + after - before) / 2
        # The corners are on the face towards the corridor, the box is behind it.
        across = side * WALL_THICKNESS / 2
        boxes.append(Box(
            x + along * math.cos(yaw) - across * math.sin(yaw),
            y + along * math.sin(yaw) + across * math.cos(yaw), yaw, length + before + after))
    return boxes


def wall_corners(samples, offset):
    """
    Return the corners of a closed polygon that follows the corridor edge within the tolerance.

    A corner may be beside the edge by the tolerance: that takes fewer pieces than corners on it.
    """
    edge = [s.beside(offset) for s in samples]
    edge.append(edge[0])
    shifts = (0.0, -WALL_TOLERANCE, WALL_TOLERANCE)
    corners = [edge[0]]
    at = 0
    while True:
        best = (at, None)
        for shift in shifts:
            for j in range(at + 1, len(edge)):
                last = j == len(edge) - 1
                corner = edge[0] if last else samples[j].beside(offset + shift)
                if not is_close(edge[at + 1:j], corners[-1], corner):
                    break
                if j > best[0]:
                    best = (j, corner)
        at, corner = best
        if at == len(edge) - 1:
            return corners
        corners.append(corner)


def is_close(points, a, b):
    """Check that all points are within the tolerance of the line through a and b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    limit = WALL_TOLERANCE * math.hypot(dx, dy)
    return all(abs(dx * (y - a[1]) - dy * (x - a[0])) <= limit for x, y in points)


def place_pillars(rng, samples, width):
    """Stand pillars in the corridor, each with a wide enough passage on one side."""
    pillars = []
    at = rng.uniform(*PILLAR_SPACING)
    while at <= len(samples) * STEP - PILLAR_SPACING[0]:
        radius = rng.uniform(*PILLAR_RADIUS)
        least = max(0.0, MIN_PASSAGE + radius - width / 2)
        offset = rng.choice((-1, 1)) * rng.uniform(least, PILLAR_OFFSET)
        pillars.append(Pillar(*samples[int(at / STEP)].beside(offset), radius))
        at += rng.uniform(*PILLAR_SPACING)
    return pillars


GREY = '<ambient>0.3 0.3 0.35 1</ambient><diffuse>0.5 0.5 0.6 1</diffuse>'


def glow(red, green, blue):
    colour = f'{red} {green} {blue} 1'
    return (f'<ambient>{colour}</ambient><diffuse>{colour}</diffuse>'
            f'<emissive>{colour}</emissive>')


def static_model(name, parts):
    return ET.fromstring(
        f'<model name="{name}"><static>true</static><link name="link">{"".join(parts)}</link>'
        '</model>')


def pillars_model(pillars):
    def shape(kind, name, pillar, z, height, material=''):
        return (
            f'<{kind} name="{name}"><pose>{pillar.x:.4f} {pillar.y:.4f} {z} 0 0 0</pose>'
            f'<geometry><cylinder><radius>{pillar.radius:.4f}</radius><length>{height}</length>'
            f'</cylinder></geometry>{material}</{kind}>')

    parts = []
    for i, pillar in enumerate(pillars):
        body = (pillar, WALL_HEIGHT / 2, WALL_HEIGHT)
        cap = (pillar, WALL_HEIGHT + STRIP_HEIGHT / 2, STRIP_HEIGHT)
        parts += [
            shape('collision', f'pillar_{i}', *body),
            shape('visual', f'pillar_{i}_visual', *body, f'<material>{GREY}</material>'),
            shape('visual', f'pillar_{i}_cap', *cap,
                  f'<material>{glow(0.9, 0.4, 0)}</material>')]
    return static_model('pillars', parts)


def walls_model(boxes):
    def shape(kind, name, box, z, height, material=''):
        return (
            f'<{kind} name="{name}">'
            f'<pose>{box.x:.4f} {box.y:.4f} {z} 0 0 {box.yaw:.5f}</pose>'
            f'<geometry><box><size>{box.length:.4f} {WALL_THICKNESS} {height}</size></box>'
            f'</geometry>{material}</{kind}>')

    parts = []
    for i, box in enumerate(boxes):
        wall = (box, WALL_HEIGHT / 2, WALL_HEIGHT)
        strip = (box, WALL_HEIGHT + STRIP_HEIGHT / 2, STRIP_HEIGHT)
        parts += [
            shape('collision', f'wall_{i}', *wall),
            shape('visual', f'wall_{i}_visual', *wall, f'<material>{GREY}</material>'),
            shape('visual', f'wall_{i}_strip', *strip, f'<material>{glow(0, 0.6, 0.8)}</material>')]
    return static_model('walls', parts)


def write_track(seed, template, directory, pillars=True):
    """Write track_<seed>.sdf, the template world with a new track, and track_<seed>.json."""
    track = generate(seed, pillars)
    sdf = ET.parse(template)
    world = sdf.find('world')
    world.remove(world.find("model[@name='walls']"))
    world.append(walls_model(track.walls))
    world.append(pillars_model(track.pillars))
    ET.indent(sdf)

    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f'track_{track.seed}.sdf'
    sdf.write(path, encoding='utf-8', xml_declaration=True)
    path.with_suffix('.json').write_text(json.dumps({
        'seed': track.seed,
        'width': round(track.width, 4),
        'length': round(track.length, 4),
        'start': [round(value, 5) for value in track.start],
        'pillars': [[round(v, 4) for v in (p.x, p.y, p.radius)] for p in track.pillars],
        'centreline': [[round(x, 4), round(y, 4)] for x, y in track.centreline],
    }) + '\n')
    return track, path
