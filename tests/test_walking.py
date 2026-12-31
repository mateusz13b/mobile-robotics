"""The saved policy walks: one short walk without a GPU."""

from pathlib import Path

import pytest

pytest.importorskip('torch')
pytest.importorskip('mujoco_warp')

from sure_footed.policy import Policy  # noqa: E402
from sure_footed.terrain import flat  # noqa: E402
from sure_footed.walk import has_fallen, walk  # noqa: E402

WALK = Path(__file__).parent.parent / 'models' / 'walk.pt'


def test_walks_at_the_wanted_speed():
    ground, falls = flat(), []
    record = walk(Policy(WALK, ground, (0.8, 0, 0)), 5, ground,
                  on_decision=lambda model, data: falls.append(has_fallen(data, ground)))
    assert not any(falls)
    late = record.time > 2
    distance = record.base[late, 0][-1] - record.base[late, 0][0]
    assert distance / 3 == pytest.approx(0.8, abs=0.15)
    assert record.summary()['share_above_90_load'] < 0.05
