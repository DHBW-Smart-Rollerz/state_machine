"""Tests of the lanes, without ROS."""

import math

import pytest

from state_machine.input.environment import Environment
from state_machine.input.raw_data import RawData
from state_machine.logic.sensors import Sensors


class Bench:
    """Environment with raw data that is set by hand."""

    def __init__(self):
        self.raw = RawData()
        self.sensors = Sensors()
        self.environment = Environment(self.raw)
        self.time = 0.0

    def see(self, right, left):
        """Store a new pair of paths, like the subscribers do."""
        self.raw.right_path = right
        self.raw.left_path = left
        self.raw.path_count += 1

    def tick(self, wait=0.02):
        self.time += wait
        return self.environment.tick(self.sensors, {"LANE_FOLLOW"}, self.time)


@pytest.fixture
def bench() -> Bench:
    return Bench()


@pytest.mark.parametrize(
    ("right_y", "lane"),
    [
        # y of the right lane in metres, the left lane is 0.4 m further to the left
        (0.0, "right"),
        (0.09, "right"),
        (-0.09, "right"),
        (-0.11, None),
        (-0.2, None),  # exactly on the centre line
        (-0.29, None),
        (-0.31, "left"),
        (-0.4, "left"),
        (0.3, None),  # right of the road
        (-0.7, None),  # left of the road
    ],
)
def test_lane_counts_only_if_smarty_is_completely_in_it(bench, right_y, lane):
    # A curve ahead must not matter, only the place where Smarty is
    bench.see((0.5, -0.8, 0.0, right_y), (0.5, -0.8, 0.0, right_y + 0.4))
    bench.tick()
    assert bench.sensors.lane == lane


def test_passes_on_the_paths(bench):
    bench.see((0.1, 0.0), (0.1, 0.4))
    bench.tick()
    assert bench.sensors.right_path == (0.1, 0.0)
    assert bench.sensors.left_path == (0.1, 0.4)


def test_knows_no_lane_before_the_first_path(bench):
    bench.tick()
    assert bench.sensors.right_path is None
    assert bench.sensors.lane is None


def test_forgets_old_paths_and_goes_on_with_new_ones(bench):
    bench.see((0.0,), (0.4,))
    bench.tick()
    bench.tick(wait=0.48)
    assert bench.sensors.lane == "right"
    bench.tick(wait=0.04)
    assert bench.sensors.right_path is None
    assert bench.sensors.left_path is None
    assert bench.sensors.lane is None
    # The same values again, but in a new message
    bench.see((0.0,), (0.4,))
    bench.tick()
    assert bench.sensors.lane == "right"


@pytest.mark.parametrize("path", [(), (0.0, math.nan), (math.inf, 0.0)])
def test_ignores_unusable_paths(bench, path):
    bench.see(path, (0.4,))
    bench.tick()
    assert bench.sensors.right_path is None
    assert bench.sensors.left_path == (0.4,)


def test_contradicting_paths_are_no_lane(bench):
    bench.see((0.0,), (0.05,))
    bench.tick()
    assert bench.sensors.lane is None
