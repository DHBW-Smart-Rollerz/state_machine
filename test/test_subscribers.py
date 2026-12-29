"""Tests that every message arrives in RawData. Needs the messages, but no node."""

import pytest
from geometry_msgs.msg import Point, Pose, PoseStamped
from state_msgs.msg import Float32ArrayStamped, State
from state_msgs.msg import TrackedObject as TrackedObjectMsg
from std_msgs.msg import (
    Bool,
    Float32,
    Float32MultiArray,
    String,
    UInt8,
    UInt8MultiArray,
)

from state_machine.input.raw_data import CrossingLine, RawData, TrackedObject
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
        (
            "parking_target_subscriber",
            PoseStamped(pose=Pose(position=Point(x=900.0, y=-320.0))),
            "parking_target_y",
            -320.0,
        ),
        (
            "known_landmarks_subscriber",
            UInt8MultiArray(data=[2, 0]),
            "known_landmarks",
            frozenset({0, 2}),
        ),
        ("turning_subscriber", String(data="left"), "turning", "left"),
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


def test_crossing_lines():
    raw = RawData()
    lines = [
        1.0,
        500.0,
        200.0,
        510.0,
        -200.0,
        1.0,
        5.0,
        700.0,
        -300.0,
        900.0,
        -300.0,
        0.5,
    ]
    # One value is missing in the last line
    msg = Float32MultiArray(data=[*lines, 0.0, 1.0, 1.0, 1.0, 1.0])
    receive(raw, "crossing_subscriber", msg)
    assert raw.crossing_lines == [
        CrossingLine(1, 500.0, 200.0, 510.0, -200.0, 1.0),
        CrossingLine(5, 700.0, -300.0, 900.0, -300.0, 0.5),
    ]
    # Sent all the time while the crossing detection is not active
    receive(raw, "crossing_subscriber", Float32MultiArray())
    assert raw.crossing_lines == []
    assert raw.crossing_count == 2


def test_start_line():
    raw = RawData()
    receive(raw, "start_line_subscriber", Float32(data=750.0))
    # The same value again is still a new measurement
    receive(raw, "start_line_subscriber", Float32(data=750.0))
    assert raw == RawData(start_line_distance=750.0, start_line_count=2)


@pytest.mark.parametrize(
    ("key", "msg", "expected"),
    [
        (
            "parking_state_subscriber",
            String(data="search"),
            RawData(parking_state="search", parking_state_count=2),
        ),
        (
            "route_found_subscriber",
            Bool(data=True),
            RawData(route_found=True, route_count=2),
        ),
        (
            "landmark_passed_subscriber",
            UInt8(data=3),
            RawData(passed_landmark=3, landmark_count=2),
        ),
    ],
)
def test_counts_messages(key, msg, expected):
    raw = RawData()
    receive(raw, key, msg)
    receive(raw, key, msg)
    assert raw == expected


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
