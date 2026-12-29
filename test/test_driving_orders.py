"""Tests of the driving orders, without ROS and without the statechart."""

import re
from math import inf
from pathlib import Path

import pytest

from state_machine.output.driving_orders import (
    DrivingOrders,
    DrivingSettings,
    build_orders,
)

CHART = (Path(__file__).parents[1] / "config" / "smarty.yaml").read_text()
SETTINGS = DrivingSettings()


@pytest.fixture
def orders() -> DrivingOrders:
    return DrivingOrders(SETTINGS)


def test_table_contains_exactly_the_orders_of_the_chart():
    used = set(re.findall(r"output\.drive\('(\w+)'\)", CHART))
    # The only order that is put together: 'cross_' + direction
    assert CHART.count("output.drive(") == CHART.count("output.drive('")
    assert "output.drive('cross_' + direction)" in CHART
    used |= {"cross_straight", "cross_left", "cross_right"}
    assert set(build_orders(SETTINGS)) == used


def test_unknown_order_raises(orders):
    with pytest.raises(KeyError):
        orders.start("rigth_lane")


def test_stands_still_before_the_first_order(orders):
    assert orders.update(None).speed == 0.0


@pytest.mark.parametrize(
    ("name", "lane", "direction"),
    [
        ("right_lane", "right", "straight"),
        ("both_lanes", "both", "straight"),
        ("change_lane_left", "left", "straight"),
        ("cross_left", "right", "left"),
        ("cross_right", "right", "right"),
        # The rules forbid steering when the remote control takes over
        ("brake_immediately", None, "straight"),
    ],
)
def test_lane_and_direction(orders, name, lane, direction):
    orders.start(name)
    command = orders.update(None)
    assert (command.lane, command.direction) == (lane, direction)


@pytest.mark.parametrize("name", ["stop_at_line", "stop_before_crosswalk"])
def test_stops_within_the_150_mm_of_the_rules(orders, name):
    orders.start(name)
    distance = 600.0
    while (speed := orders.update(distance).speed) > 0:
        distance -= speed * 1000 * 0.02  # driven in one tick of 20 ms
    assert 0 < distance <= 150


def test_does_not_start_again_if_the_distance_is_noisy(orders):
    orders.start("stop_at_line")
    orders.update(SETTINGS.line_gap)
    assert orders.update(SETTINGS.line_gap + 20).speed == 0.0


def test_stands_only_as_long_as_the_distance_is_unknown(orders):
    orders.start("stop_at_line")
    assert orders.update(None).speed == 0.0
    assert orders.update(500.0).speed == SETTINGS.slow_speed


def test_new_order_forgets_that_the_last_one_has_arrived(orders):
    orders.start("stop_at_line")
    orders.update(0.0)
    orders.start("wait_before_obstacle")
    assert orders.update(800.0).speed == SETTINGS.slow_speed


@pytest.mark.parametrize(
    ("distance", "speed"),
    [
        pytest.param(None, 0.0, id="unknown"),
        pytest.param(200.0, 0.0, id="too close, never backwards"),
        pytest.param(300.0, 0.0, id="at the gap"),
        pytest.param(400.0, 0.2, id="a bit further"),
        pytest.param(2000.0, 0.3, id="far away, limited"),
    ],
)
def test_follow_adapts_the_speed(orders, distance, speed):
    orders.start("follow")
    assert orders.update(distance).speed == pytest.approx(speed)


def test_follow_keeps_more_than_300_mm(orders):
    """Drive behind an obstacle with 0.2 m/s that suddenly stops after 10 s."""
    orders.start("follow")
    distance, distances = 800.0, []
    for tick in range(1000):
        obstacle = 0.2 if tick < 500 else 0.0
        distance += (obstacle - orders.update(distance).speed) * 1000 * 0.02
        distances.append(distance)
    assert min(distances) >= 300
    assert distances[499] == pytest.approx(400, abs=5)


def test_speed_limit_only_slows_down(orders):
    orders.start("both_lanes")
    assert orders.update(None, limit_active=True).speed == SETTINGS.speed_limit
    orders.start("right_lane")
    assert orders.update(None, limit_active=True).speed == SETTINGS.right_lane_speed


def test_remote_control_has_no_limit_in_debug_mode(orders):
    orders.start("remote_unlimited")
    command = orders.update(None, limit_active=True)
    assert command.remote
    assert command.speed == inf
