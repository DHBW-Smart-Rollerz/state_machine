"""Tests of the ROS node. The ticks are called directly instead of by the timer."""

from pathlib import Path
from unittest.mock import Mock

import pytest
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.utilities import try_shutdown

from state_machine.state_machine_node import PARAMETERS, StateMachine

PARAMS_PATH = Path(__file__).parents[1] / "config" / "ros_params.yaml"


@pytest.fixture
def ros():
    # A domain of its own, so that the tests never send anything to a real car
    rclpy.init(domain_id=87)
    yield
    try_shutdown()


@pytest.fixture
def node(ros):
    node = StateMachine()
    yield node
    node.destroy_node()


class FakeInput:
    """An input module that sends the events we give it."""

    def __init__(self):
        self.events = []
        self.seen_states = set()

    def tick(self, sensors, active, time):
        self.seen_states = active
        events, self.events = self.events, []
        return events


def flatten(params: dict, prefix: str = "") -> dict:
    """Write nested parameters like ROS does: {a: {b: 1}} becomes {'a.b': 1}."""
    flat = {}
    for name, value in params.items():
        if isinstance(value, dict):
            flat |= flatten(value, f"{prefix}{name}.")
        else:
            flat[prefix + name] = value
    return flat


def test_parameter_file_matches_the_node():
    file = yaml.safe_load(PARAMS_PATH.read_text())
    params = flatten(file["state_machine"]["ros__parameters"])
    # debug belongs to SmartyNode, and state is not meant to be changed by the file
    assert params.keys() - {"debug"} == PARAMETERS.keys() - {"state"}
    for name in params.keys() - {"debug"}:
        # ROS refuses to start with 1 instead of 1.0
        assert type(params[name]) is type(PARAMETERS[name]), name


def test_waits_for_a_mode_after_the_start(node):
    node.tick(0.02)
    assert "MODE_SELECT" in node.sm.configuration


def test_connects_input_statechart_and_output(node):
    module = FakeInput()
    node.inputs = [module]
    node.tick(0.02)
    node.sensors.mode = "obstacle"
    node.tick(0.04)
    module.events = [("ready", {})]
    node.tick(0.06)
    # The inputs see the states from before the tick
    assert "MODE_SELECT" in module.seen_states
    assert "ARMED" in node.sm.configuration


def test_passes_on_the_values_of_an_event(node):
    module = FakeInput()
    node.inputs = [module]
    node.sensors.mode = "obstacle"
    names = ["ready", "gate_opened", "box_exited", "intersection_detected"]
    for i, name in enumerate(names):
        node.tick(i * 0.02)
        module.events = [(name, {})]
    node.tick(1.0)
    module.events = [("intersection_type_detected", {"type": "stop_line"})]
    node.tick(1.02)
    assert "X_STOP" in node.sm.configuration


def test_time_does_not_run_backwards_if_a_rosbag_starts_again(node):
    node.tick(10.0)
    # The last tick was later than now, as after a jump back
    node._last_time = node._time_source.now() + Duration(seconds=60)
    node._on_timer()
    assert node.sim_clock.time == pytest.approx(10.0)


def test_uses_the_speeds_of_the_parameters(ros):
    try_shutdown()
    args = ["--ros-args", "-p", "driving.start_box_speed:=0.15"]
    rclpy.init(domain_id=87, args=args)
    node = StateMachine()
    velocity = Mock()
    node.output._publishers = {
        **node.output._publishers,
        "velocity_publisher": velocity,
    }
    node.output.drive("straight")
    node.output.publish()
    node.stop()
    sent = [call.args[0].data for call in velocity.publish.call_args_list]
    assert sent == pytest.approx([0.15, 0.0])
    node.destroy_node()


def test_debug_does_not_unlock_the_remote_control(node):
    node.set_parameters([Parameter("debug", value=True)])
    assert node.sm.context["debug"] is False
