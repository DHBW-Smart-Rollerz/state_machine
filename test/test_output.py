"""Tests of the output with recorded messages, no running ROS node is needed."""

import re
from pathlib import Path
from unittest.mock import Mock

import pytest
from sismic.clock import SimulatedClock
from sismic.io import import_from_yaml
from smarty_utils.enums import Light

from state_machine.logic.interpreter import HarelInterpreter
from state_machine.logic.sensors import Sensors
from state_machine.output.driving_orders import DrivingSettings
from state_machine.output.output import PUBLISHERS, TOPICS, Output

CHART_PATH = Path(__file__).parents[1] / "config" / "smarty.yaml"


class Recorder:
    """An output whose publishers only remember the messages."""

    def __init__(self):
        self.publishers = {key: Mock() for key in PUBLISHERS}
        # Straight lanes, the left one 400 mm beside the right one
        self.sensors = Sensors(right_path=(0.0, 0.0), left_path=(0.0, 0.4))
        self.output = Output(self.publishers, self.sensors)

    def pose(self) -> tuple[float, float, float]:
        """Publish and return the target pose that was sent last."""
        self.output.publish()
        msg = self.publishers["target_pose_publisher"].publish.call_args.args[0]
        return (msg.x, msg.y, msg.z)

    def sent(self, key: str) -> object:
        """Publish and return the value of the message that was sent by a publisher."""
        self.output.publish()
        return self.publishers[key].publish.call_args.args[0].data


@pytest.fixture
def recorder() -> Recorder:
    return Recorder()


def test_every_method_of_the_chart_exists():
    used = set(re.findall(r"output\.(\w+)\(", CHART_PATH.read_text()))
    assert used == {"drive", "indicator", "light_code", "speed_limit", "plan_route"}
    assert all(callable(getattr(Output, name)) for name in used)


def test_every_publisher_has_a_topic():
    assert PUBLISHERS.keys() == TOPICS.keys()


def test_nothing_is_sent_before_the_end_of_the_tick(recorder):
    recorder.output.drive("right_lane")
    recorder.output.indicator("left")
    recorder.output.plan_route(0)
    assert not any(p.publish.called for p in recorder.publishers.values())
    recorder.output.publish()
    assert all(p.publish.call_count == 1 for p in recorder.publishers.values())


def test_asks_for_a_route_only_once(recorder):
    target = recorder.publishers["navigation_target_publisher"].publish
    recorder.output.publish()
    assert not target.called
    # 0 is the first landmark
    recorder.output.plan_route(0)
    assert recorder.sent("navigation_target_publisher") == 0
    recorder.output.publish()
    assert target.call_count == 1


def test_only_the_last_order_of_a_tick_counts(recorder):
    recorder.output.drive("right_lane")
    recorder.output.drive("stand_still")
    assert recorder.sent("velocity_publisher") == 0.0


@pytest.mark.parametrize("order", ["remote_limited", "remote_unlimited"])
def test_sends_no_speed_while_the_remote_control_drives(recorder, order):
    recorder.output.drive(order)
    assert recorder.sent("velocity_publisher") == 0.0


def test_speed_limit_slows_down_until_it_is_lifted(recorder):
    recorder.output.drive("both_lanes")
    recorder.output.speed_limit(active=True)
    assert recorder.sent("velocity_publisher") == pytest.approx(0.83)
    recorder.output.speed_limit(active=False)
    assert recorder.sent("velocity_publisher") == pytest.approx(1.0)


def test_uses_the_current_distance_in_every_tick(recorder):
    recorder.output.drive("stop_at_line")
    recorder.sensors.distance = 500.0
    assert recorder.sent("velocity_publisher") > 0
    recorder.sensors.distance = 50.0
    assert recorder.sent("velocity_publisher") == 0.0


@pytest.mark.parametrize(
    ("order", "lane"),
    [
        ("right_lane", "right_lane"),
        ("left_lane", "left_lane"),
        ("both_lanes", "both_lanes"),
    ],
)
def test_goal_lane(recorder, order, lane):
    recorder.output.drive(order)
    assert recorder.sent("goal_lane_publisher") == lane


def test_keeps_the_goal_lane_while_standing_still(recorder):
    recorder.output.drive("left_lane")
    recorder.output.publish()
    recorder.output.drive("brake_immediately")
    assert recorder.sent("goal_lane_publisher") == "left_lane"


@pytest.mark.parametrize(
    ("order", "y"),
    [("right_lane", 0.0), ("both_lanes", 0.0), ("change_lane_left", 0.4)],
)
def test_steers_to_the_path_of_the_lane(recorder, order, y):
    recorder.output.drive(order)
    assert recorder.pose() == (0.0, y, 0.0)


def test_target_pose_in_a_curve():
    # y = 0.5 x² + 1 x + 0.1, so at x = 1 m: y = 1.6 and slope = 2
    sensors = Sensors(right_path=(0.5, 1.0, 0.1))
    publishers = {key: Mock() for key in PUBLISHERS}
    output = Output(publishers, sensors, DrivingSettings(lookahead=1000.0))
    output.drive("right_lane")
    output.publish()
    pose = publishers["target_pose_publisher"].publish.call_args.args[0]
    assert (pose.x, pose.y) == pytest.approx((1.0, 1.6))
    assert pose.z == pytest.approx(63.435, abs=0.001)  # degrees, not radians


@pytest.mark.parametrize("order", ["straight", "brake_immediately"])
def test_steers_straight_ahead_without_a_lane(recorder, order):
    recorder.sensors.right_path = (1.0, 0.3)
    recorder.output.drive(order)
    assert recorder.pose() == (0.0, 0.0, 0.0)


def test_does_not_drive_blindly_if_the_path_is_unknown(recorder):
    recorder.sensors.right_path = None
    recorder.output.drive("right_lane")
    assert recorder.sent("velocity_publisher") == 0.0
    recorder.publishers["target_pose_publisher"].publish.assert_not_called()


def test_leaves_the_start_box_without_a_path(recorder):
    recorder.sensors.right_path = None
    recorder.output.drive("straight")
    assert recorder.sent("velocity_publisher") == pytest.approx(0.2)


def test_direction_at_the_intersection(recorder):
    recorder.output.drive("cross_left")
    assert recorder.sent("direction_publisher") == "left"


@pytest.mark.parametrize(
    ("direction", "light"),
    [
        ("off", Light.NORMAL),
        ("left", Light.BLINK_LEFT),
        ("right", Light.BLINK_RIGHT),
        ("hazard", Light.WARN),
    ],
)
def test_indicator(recorder, direction, light):
    recorder.output.indicator(direction)
    assert recorder.sent("lights_publisher") == light.value


def test_drives_a_manoeuvre_together_with_the_statechart(recorder):
    """From the selected mode to the lane change, then the remote control takes over."""
    clock = SimulatedClock()
    sm = HarelInterpreter(
        import_from_yaml(filepath=str(CHART_PATH)),
        initial_context={
            "sensors": recorder.sensors,
            "output": recorder.output,
            "debug": False,
        },
        clock=clock,
    )

    def tick(*events: str) -> tuple[object, object, object]:
        clock.time += 0.02
        for event in events:
            sm.queue(event)
        sm.execute(max_steps=100)
        keys = ("velocity_publisher", "goal_lane_publisher", "lights_publisher")
        return tuple(recorder.sent(key) for key in keys)

    tick()
    recorder.sensors.mode = "obstacle"
    tick()
    tick("ready")
    tick("gate_opened")
    assert tick("box_exited") == (0.5, "right_lane", Light.NORMAL.value)

    recorder.sensors.distance = 900.0
    velocity, *_ = tick("static_obstacle_detected")
    assert velocity == pytest.approx(0.1)

    recorder.sensors.left_lane_clear = True
    velocity, lane, light = tick()
    assert velocity == pytest.approx(0.2)
    assert (lane, light) == ("left_lane", Light.BLINK_LEFT.value)

    recorder.sensors.remote_active = True
    velocity, _, light = tick()
    assert (velocity, light) == (0.0, Light.NORMAL.value)
