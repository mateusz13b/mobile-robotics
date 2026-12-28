import subprocess
import time

import pytest
from racer_bench.series import (
    DOMAIN_IDS, DomainIds, end_group, group_members, parse_seeds, read_race, write_race)
from racer_sim.race import NO_PROGRESS, RaceResult, Sample


def test_seeds():
    assert parse_seeds('7') == [7]
    assert parse_seeds('0-4,7, 12') == [0, 1, 2, 3, 4, 7, 12]
    assert parse_seeds('3,1-3') == [3, 1, 2]


@pytest.mark.parametrize('text', ['', '1,', 'a', '-3', '1-', '4-2', '1-2-3', '1.5'])
def test_refuses_what_is_not_a_seed(text):
    with pytest.raises(ValueError):
        parse_seeds(text)


@pytest.mark.parametrize('text', ['1000', '990-1000', '3,1019', '5000'])
def test_exam_seeds_need_permission(text):
    with pytest.raises(ValueError, match='--exam'):
        parse_seeds(text)
    assert parse_seeds(text, exam=True)


def test_domain_ids_are_valid_and_differ():
    ids = DomainIds()
    taken = [ids.take() for _ in DOMAIN_IDS]
    assert len(set(taken)) == len(taken)
    assert min(taken) > 0 and max(taken) <= 232


def test_domain_id_is_reused_late_and_only_when_given_back():
    ids = DomainIds(avoid={1})
    first, second = ids.take(), ids.take()
    assert 1 not in (first, second)
    ids.give_back(first)
    later = [ids.take() for _ in range(len(DOMAIN_IDS) - 2)]
    assert later[-1] == first
    assert second not in later


def test_ends_a_group_whose_parent_is_gone():
    # The parent ends at once and leaves a child that ignores the interrupt.
    process = subprocess.Popen(
        ['sh', '-c', 'trap "" INT; sleep 60 & exit'], start_new_session=True)
    process.wait()
    assert group_members(process.pid)
    start = time.monotonic()
    end_group(process.pid, patience=0.5)
    assert not group_members(process.pid)
    assert 0.5 < time.monotonic() - start < 5
    end_group(process.pid)  # nothing left: not an error


def test_result_survives_the_file(tmp_path):
    race = RaceResult(
        40.0, [15.5], 0, float('inf'), 2, 1, 1.2, 1.3, NO_PROGRESS, 0.02, 0.04,
        [Sample(*range(11))])
    path = tmp_path / 'result.json'
    assert read_race(path) is None
    write_race(path, race)
    assert read_race(path) == race
