"""Tests that every message arrives in RawData. Needs the messages, but no node."""

import pytest
from state_msgs.msg import Float32ArrayStamped, State
from state_msgs.msg import TrackedObject as TrackedObjectMsg
from std_msgs.msg import Bool, Float32, UInt8

from state_machine.input.raw_data import RawData, TrackedObject
from state_machine.input.subscribers import TOPICS, Subscribers


def receive(raw: RawData, key: str, msg: object) -> None:
    """Call the callback of a topic like ROS does."""
    msg_type, callback, _ = Subscribers(raw).topics()[key]
    assert isinstance(msg, msg_type)
    callback(msg)


def test_every_topic_has_a_callback():
    assert Subscribers(RawData()).topics().keys() == TOPICS.keys()


@pytest.mark.parametrize(
    ("key", "msg", "field", "value"),
    [
        ("rc_state_subscriber", UInt8(data=1), "rc_state", 1),
        ("drive_mode_subscriber", UInt8(data=2), "drive_mode", 2),
        ("velocity_subscriber", Float32(data=0.5), "velocity", 0.5),
        ("ready_button_subscriber", Bool(data=True), "ready_button", True),
        ("mode_clear_button_subscriber", Bool(data=True), "mode_clear_button", True),
        ("stop_button_subscriber", Bool(data=True), "stop_button", True),
    ],
)
def test_simple_messages(key, msg, field, value):
    raw = RawData()
    receive(raw, key, msg)
    expected = RawData()
    setattr(expected, field, value)
    assert raw == expected  # and nothing else has changed


def test_paths():
    raw = RawData()
    receive(raw, "right_path_subscriber", Float32ArrayStamped(data=[0.5, 0.0]))
    receive(raw, "left_path_subscriber", Float32ArrayStamped(data=[0.5, 0.25]))
    assert raw.right_path == (0.5, 0.0)
    assert raw.left_path == (0.5, 0.25)
    assert raw.path_count == 2


def test_tracked_objects_are_replaced():
    raw = RawData()
    obj = TrackedObjectMsg(
        tracked_id=7.0,
        class_id=2.0,
        position_x=900.0,
        position_y=-50.0,
        velocity_x=-300.0,
        velocity_y=10.0,
        confidence=0.8,
        width=200.0,
    )
    receive(raw, "tracking_subscriber", State(tracked_objects=[obj]))
    assert raw.tracked_objects == [
        TrackedObject(7, 2, 900.0, -50.0, -300.0, 10.0, 0.8, 200.0)
    ]
    receive(raw, "tracking_subscriber", State())
    assert raw.tracked_objects == []
    assert raw.tracking_count == 2
