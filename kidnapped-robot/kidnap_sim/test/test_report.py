import math

from kidnap_sim.report import Kidnapping, summary, table

RUNS = [
    Kidnapping('own', 3, 1, 'room_7', True, True, 2.0, 0.03, 0.0),
    Kidnapping('own', 3, 2, 'room_1', False, True, 4.0, 0.05, 1.0),
    Kidnapping('amcl', 3, 1, 'room_7', True, False, math.inf, math.inf, 30.0),
]


def test_summary():
    lines = summary(RUNS).splitlines()
    assert lines[2] == '| own | 2 of 2 | 1 of 1 | 3.0 s (4.0) | 4.0 cm | 0.5 s |'
    assert lines[3] == '| amcl | 0 of 1 | 0 of 1 | - | - | 30.0 s |'


def test_table():
    lines = table(RUNS).splitlines()
    assert lines[1] == 'own,3,1,room_7,1,1,2.00,0.03,0.00'
    assert lines[3] == 'amcl,3,1,room_7,1,0,,,30.00'
