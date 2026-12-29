"""The mission node must not blame rubbish for a navigation node that is still starting."""

import os
from types import SimpleNamespace

import pytest

_ENABLED = os.environ.get('RUN_ROS_TESTS') == '1'
pytestmark = [pytest.mark.ros, pytest.mark.skipif(not _ENABLED, reason='Set RUN_ROS_TESTS=1')]


class Rejected:
    """The answer to a goal that navigation did not take."""

    def done(self):
        return True

    def result(self):
        return SimpleNamespace(accepted=False)


@pytest.fixture
def mission(monkeypatch):
    import rclpy
    from cleaner_app.ros.mission_node import MissionNode
    monkeypatch.setenv('ROS_DOMAIN_ID', '74')
    rclpy.init()
    node = MissionNode()
    node.controller.start()
    node.nav_token, node.target_id = node.controller.generation, 5
    yield node
    node.pool.shutdown()
    node.destroy_node()
    rclpy.shutdown()


def reject(node, times):
    import time
    for _ in range(times):
        node.nav_started = time.monotonic()
        node.nav_future = Rejected()
        node.poll_navigation()


def test_navigation_that_is_not_ready_costs_no_rubbish(mission):
    reject(mission, 10)
    assert not mission.excluded
    assert mission.controller.running


def test_lasting_rejection_is_a_failure_of_the_target(mission):
    reject(mission, 1)
    mission.rejected_since -= 60.
    reject(mission, 3)
    assert mission.excluded == {5}
