import math

from kidnap_sim.judge import compose, judge, Stamped
import pytest


def standing(begin, end, x=0.0, y=0.0, heading=0.0, sure=True, step=0.1):
    return [Stamped(begin + i * step, x, y, heading, sure)
            for i in range(round((end - begin) / step))]


TRUTH = standing(0, 100)


def test_recovery_counts_from_the_kidnapping():
    estimates = standing(0, 22, x=5.0) + standing(22, 100, x=0.1)
    verdict = judge(TRUTH, estimates, 10, 90)
    assert verdict.recovered
    assert verdict.seconds == pytest.approx(12, abs=0.2)
    assert verdict.error == pytest.approx(0.1)
    assert verdict.sure_but_wrong == pytest.approx(12, abs=0.2)


def test_passing_by_the_right_place_is_no_recovery():
    estimates = standing(0, 20, x=5.0) + standing(20, 24) + standing(24, 100, x=5.0)
    assert not judge(TRUTH, estimates, 0, 90).recovered


def test_right_place_but_wrong_way_round_is_no_recovery():
    assert not judge(TRUTH, standing(0, 100, heading=math.pi), 0, 90).recovered


def test_heading_wraps_around():
    truth = standing(0, 20, heading=math.pi - 0.01)
    assert judge(truth, standing(0, 20, heading=-math.pi + 0.01), 0, 19).recovered


def test_too_late_is_no_recovery():
    estimates = standing(0, 61, x=5.0) + standing(61, 100)
    assert not judge(TRUTH, estimates, 0, 99).recovered
    assert judge(TRUTH, estimates, 2, 99).recovered


def test_no_estimate_is_no_recovery():
    verdict = judge(TRUTH, [], 0, 90)
    assert (verdict.recovered, verdict.seconds) == (False, math.inf)
    assert verdict.sure_but_wrong == 0


def test_silence_does_not_hide_an_error():
    truth = [Stamped(i * 0.1, i * 0.1, 0.0, 0.0) for i in range(900)]  # 1 m/s
    assert not judge(truth, standing(0, 1), 0, 89).recovered


def test_doubt_is_not_sure_but_wrong():
    verdict = judge(TRUTH, standing(0, 100, x=5.0, sure=False), 0, 90)
    assert not verdict.recovered
    assert verdict.sure_but_wrong == 0


def test_compose():
    assert compose((1, 2, math.pi / 2), (3, 0, math.pi / 2)) == pytest.approx((1, 5, math.pi))
