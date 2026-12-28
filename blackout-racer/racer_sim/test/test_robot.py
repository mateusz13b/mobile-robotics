"""Checks that the safety gate and the judge know the robot as its URDF describes it."""
from pathlib import Path
import re

import pytest
from racer_sim.judge import HALF_LENGTH, HALF_WIDTH

REPOSITORY = Path(__file__).parents[3]
URDF = (REPOSITORY / 'common/rover_description/urdf/rover.urdf.xacro').read_text()
GATE = (REPOSITORY / 'blackout-racer/racer_core/include/racer_core/safety_gate.hpp').read_text()


def described(name):
    """Return a property of the xacro file."""
    return float(re.search(rf'<xacro:property name="{name}" value="([-0-9.]+)"', URDF)[1])


def limit(name):
    """Return a limit of the drive plugin."""
    return float(re.search(rf'<{name}>([-0-9.]+)</{name}>', URDF)[1])


def assumed(name):
    """Return a default of the safety gate."""
    return float(re.search(rf'double {name}{{([-0-9.]+)}}', GATE)[1])


def test_size():
    half_length = described('body_l') / 2
    half_width = max(described('body_w'), described('wheel_sep') + described('wheel_w')) / 2
    assert (assumed('half_length'), assumed('half_width')) == pytest.approx(
        (half_length, half_width))
    assert (HALF_LENGTH, HALF_WIDTH) == pytest.approx((half_length, half_width))


def test_acceleration():
    assert assumed('max_accel') == limit('max_linear_acceleration')
    assert assumed('max_turn_accel') == limit('max_angular_acceleration')
    # The gate counts on weaker brakes than the robot has.
    assert assumed('brake') < -limit('min_linear_acceleration')
    assert assumed('turn_brake') < -limit('min_angular_acceleration')
