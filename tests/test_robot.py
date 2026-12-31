"""The robot is the one of the URDF, and its motors keep their limits."""

import xml.etree.ElementTree as ElementTree

import numpy as np
import pytest

from sure_footed import motor
from sure_footed.model import JOINTS, URDF, build, limits
from sure_footed.record import Record
from sure_footed.walk import stand, walk


@pytest.fixture(scope='module')
def standing_record():
    return walk(stand, 3)


def test_model_matches_urdf():
    model, limit = build(), limits()
    masses = ElementTree.parse(URDF).getroot().iter('mass')
    assert model.body_mass.sum() == pytest.approx(sum(float(m.get('value')) for m in masses))
    assert model.nu == len(JOINTS) == 12
    np.testing.assert_allclose(model.jnt_range[1:], np.c_[limit['lower'], limit['upper']])
    np.testing.assert_allclose(model.actuator_forcerange[:, 1], limit['effort'])


def test_known_limits():
    np.testing.assert_allclose(limits()['effort'][:3], [23.7, 23.7, 45.43])
    np.testing.assert_allclose(limits()['velocity'][:3], [30.1, 30.1, 15.7])


def test_robot_stands(standing_record):
    late = standing_record.time > 2
    height = standing_record.base[late, 2]
    assert height.min() > 0.25
    assert np.ptp(height) < 0.01
    # The feet do not creep: the legs keep their angles.
    assert np.ptp(standing_record.position[late], axis=0).max() < 0.01
    weight = standing_record.mass * 9.81
    assert standing_record.foot_force[late].sum(axis=1).mean() == pytest.approx(weight, rel=0.02)


def test_motor_fades_with_speed():
    least, greatest = motor.available(np.array([0.0, 5.0, 10.0, 12.0, -10.0]), 20.0, 10.0)
    np.testing.assert_allclose(greatest, [20, 10, 0, 0, 20])
    np.testing.assert_allclose(least, [-20, -20, -20, -20, 0])


def test_torque_never_exceeds_the_limit():
    # A controller that throws the legs about asks for far more than the motors have.
    rng = np.random.default_rng(1)
    record = walk(lambda data: rng.uniform(-3, 3, 12), 2)
    limit = limits()
    assert (abs(record.torque) <= limit['effort'] + 1e-9).all()
    least, greatest = motor.available(record.velocity, limit['effort'], limit['velocity'])
    assert (record.torque <= greatest + 1e-9).all() and (record.torque >= least - 1e-9).all()


def test_numbers_of_a_known_walk():
    # One motor gives 2 N·m at 3 rad/s for 10 s while the body goes 5 m: 60 J.
    time = np.linspace(0, 10, 1001)
    one = np.zeros((1001, 12))
    one[:, 0] = 1
    record = Record(time, np.c_[time / 2, 0 * time, 0 * time], 0 * time, 0 * one, 3 * one,
                    0 * one, 2 * one, np.zeros((1001, 4)), 10.0)
    summary = record.summary()
    assert summary['energy_J'] == pytest.approx(60, rel=0.01)
    assert summary['cost_of_transport'] == pytest.approx(60 / (10 * 9.81 * 5), rel=0.01)
    assert summary['rms_torque_Nm'][0] == pytest.approx(2)


def test_record_survives_the_disk(standing_record, tmp_path):
    standing_record.save(tmp_path / 'record.npz')
    again = Record.load(tmp_path / 'record.npz')
    assert again.summary() == standing_record.summary()
