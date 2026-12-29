from courier_sim.hospital import CELL, cells, generate, LANE, write_hospital
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

SEEDS = range(20)
TEMPLATE = Path(__file__).parents[1] / 'worlds' / 'empty_floor.sdf'


def test_same_seed_same_hospital_and_people():
    first, second = generate(5), generate(5)
    assert np.array_equal(first.solid, second.solid)
    assert first.people == second.people and first.deliveries == second.deliveries
    assert generate(6).people != first.people


@pytest.mark.parametrize('seed', SEEDS)
def test_people_do_not_walk_through_anything(seed):
    hospital = generate(seed)
    assert len(hospital.people) == 6
    for person in hospital.people:
        for a, b in zip(person.route, person.route[1:] + person.route[:1]):
            for part in np.linspace(0, 1, 200):
                x, y = np.array(a[:2]) * (1 - part) + np.array(b[:2]) * part
                assert not hospital.solid[cells(y), cells(x)], (person.name, x, y)


@pytest.mark.parametrize('seed', SEEDS)
def test_places_are_free_and_apart(seed):
    hospital = generate(seed)
    assert len(set(hospital.deliveries)) == 5
    reach = cells(0.3)
    for x, y, _ in (hospital.start, *hospital.deliveries):
        row, column = cells(y), cells(x)
        assert not hospital.solid[row - reach:row + reach, column - reach:column + reach].any()


def test_nobody_stands_where_a_parcel_goes():
    for seed in SEEDS:
        hospital = generate(seed)
        stops = [p[:2] for person in hospital.people for p in person.route if p[2] > 0]
        for x, y, _ in hospital.deliveries:
            assert all(np.hypot(x - u, y - v) > 1.5 for u, v in stops)


def test_corridors_let_a_person_and_the_robot_pass():
    for seed in SEEDS:
        hospital = generate(seed)
        for middle in hospital.corridors:
            row = cells(middle)
            half = cells(LANE + 0.25)
            assert not hospital.solid[row - half:row + half, 2:-2].any()


def test_files(tmp_path):
    hospital, path = write_hospital(3, TEMPLATE, tmp_path)
    world = ET.parse(path).find('world')
    assert len(world.findall('actor')) == 6
    assert len(world.findall('include')) == len(hospital.items)
    size = path.with_suffix('.pgm').read_bytes().split(b'\n', 2)[1].split()
    assert [int(v) * CELL for v in size] == pytest.approx(hospital.size)


def test_ceiling_is_only_for_the_eye(tmp_path):
    _, path = write_hospital(3, TEMPLATE, tmp_path, ceiling=True)
    ceiling = next(m for m in ET.parse(path).iter('model') if m.get('name') == 'ceiling')
    assert not list(ceiling.iter('collision'))
