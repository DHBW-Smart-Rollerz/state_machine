"""Step 1: store every message in RawData. Nothing is decided here."""

from collections.abc import Callable
from typing import Any

import geometry_msgs.msg
import state_msgs.msg
import std_msgs.msg

from state_machine.input.raw_data import CrossingLine, RawData, TrackedObject

# Handed over to SmartyNode together with Subscribers.topics(). The keys are the names
# of the parameters, so every topic can be changed in config/ros_params.yaml
TOPICS = {
    "rc_state_subscriber": "/remote/rc_state",
    "drive_mode_subscriber": "/remote/drive_mode",
    "velocity_subscriber": "/sensor/velocity",
    "tracking_subscriber": "/tracking/state",
    "right_path_subscriber": "/path_planning/target/right",
    "left_path_subscriber": "/path_planning/target/left",
    "crossing_subscriber": "/crossing_detection/result",
    # TODO: Placeholders, nobody publishes the buttons yet
    "ready_button_subscriber": "/buttons/ready",
    "mode_clear_button_subscriber": "/buttons/mode_clear",
    "stop_button_subscriber": "/buttons/stop",
    # TODO: Placeholder, nobody detects the start line yet. We expect the distance from
    # the origin of all coordinates in mm, and no message while the line is not visible
    "start_line_subscriber": "/start_line/distance",
    # TODO: Not merged yet, so far only on a branch of the parking repository
    "parking_state_subscriber": "/parking/maneuver_state",
    "parking_target_subscriber": "/parking/target_pose",
    # TODO: Placeholders, our proposal for the navigation team
    # One answer to every ID on navigation_target_publisher: is there a route to it?
    "route_found_subscriber": "/navigation/route_found",
    # One message with the ID for every landmark that Smarty passes
    "landmark_passed_subscriber": "/navigation/landmark_passed",
    # The IDs of all landmarks in the map, whenever a new one is added
    "known_landmarks_subscriber": "/navigation/known_landmarks",
    # "left" or "right" before turning, "off" afterwards
    "turning_subscriber": "/navigation/turning",
}


class Subscribers:
    """The callbacks of all subscribed topics."""

    def __init__(self, raw: RawData):
        """Remember where to store the messages.

        Args:
            raw: The data that is read by the input modules.
        """
        self._raw = raw

    def topics(self) -> dict[str, tuple[Any, Callable[[Any], None], int | None]]:
        """Return what SmartyNode needs to create the subscribers.

        Returns:
            Message type, callback and QoS depth (None for the default) by parameter.
        """
        return {
            "rc_state_subscriber": (std_msgs.msg.UInt8, self._rc_state, None),
            "drive_mode_subscriber": (std_msgs.msg.UInt8, self._drive_mode, None),
            "velocity_subscriber": (std_msgs.msg.Float32, self._velocity, None),
            "tracking_subscriber": (state_msgs.msg.State, self._tracking, None),
            "right_path_subscriber": (
                state_msgs.msg.Float32ArrayStamped,
                self._right_path,
                None,
            ),
            "left_path_subscriber": (
                state_msgs.msg.Float32ArrayStamped,
                self._left_path,
                None,
            ),
            "crossing_subscriber": (
                std_msgs.msg.Float32MultiArray,
                self._crossing,
                None,
            ),
            "ready_button_subscriber": (std_msgs.msg.Bool, self._ready, None),
            "mode_clear_button_subscriber": (std_msgs.msg.Bool, self._mode_clear, None),
            "stop_button_subscriber": (std_msgs.msg.Bool, self._stop, None),
            "start_line_subscriber": (std_msgs.msg.Float32, self._start_line, None),
            "parking_state_subscriber": (
                std_msgs.msg.String,
                self._parking_state,
                None,
            ),
            "parking_target_subscriber": (
                geometry_msgs.msg.PoseStamped,
                self._parking_target,
                None,
            ),
            "route_found_subscriber": (std_msgs.msg.Bool, self._route_found, None),
            "landmark_passed_subscriber": (
                std_msgs.msg.UInt8,
                self._landmark_passed,
                None,
            ),
            "known_landmarks_subscriber": (
                std_msgs.msg.UInt8MultiArray,
                self._known_landmarks,
                None,
            ),
            "turning_subscriber": (std_msgs.msg.String, self._turning, None),
        }

    def _rc_state(self, msg: std_msgs.msg.UInt8) -> None:
        self._raw.rc_state = msg.data

    def _drive_mode(self, msg: std_msgs.msg.UInt8) -> None:
        self._raw.drive_mode = msg.data

    def _velocity(self, msg: std_msgs.msg.Float32) -> None:
        self._raw.velocity = msg.data

    def _ready(self, msg: std_msgs.msg.Bool) -> None:
        self._raw.ready_button = msg.data

    def _mode_clear(self, msg: std_msgs.msg.Bool) -> None:
        self._raw.mode_clear_button = msg.data

    def _stop(self, msg: std_msgs.msg.Bool) -> None:
        self._raw.stop_button = msg.data

    def _right_path(self, msg: state_msgs.msg.Float32ArrayStamped) -> None:
        self._raw.right_path = tuple(msg.data)
        self._raw.path_count += 1

    def _left_path(self, msg: state_msgs.msg.Float32ArrayStamped) -> None:
        self._raw.left_path = tuple(msg.data)
        self._raw.path_count += 1

    def _crossing(self, msg: std_msgs.msg.Float32MultiArray) -> None:
        # Six values per line. An incomplete line at the end is left out
        lines = zip(*[iter(msg.data)] * 6, strict=False)
        self._raw.crossing_lines = [
            CrossingLine(int(line_type), *rest) for line_type, *rest in lines
        ]
        self._raw.crossing_count += 1

    def _start_line(self, msg: std_msgs.msg.Float32) -> None:
        self._raw.start_line_distance = msg.data
        self._raw.start_line_count += 1

    def _parking_state(self, msg: std_msgs.msg.String) -> None:
        self._raw.parking_state = msg.data
        self._raw.parking_state_count += 1

    def _parking_target(self, msg: geometry_msgs.msg.PoseStamped) -> None:
        self._raw.parking_target_y = msg.pose.position.y

    def _route_found(self, msg: std_msgs.msg.Bool) -> None:
        self._raw.route_found = msg.data
        self._raw.route_count += 1

    def _landmark_passed(self, msg: std_msgs.msg.UInt8) -> None:
        self._raw.passed_landmark = msg.data
        self._raw.landmark_count += 1

    def _known_landmarks(self, msg: std_msgs.msg.UInt8MultiArray) -> None:
        self._raw.known_landmarks = frozenset(msg.data)

    def _turning(self, msg: std_msgs.msg.String) -> None:
        self._raw.turning = msg.data

    def _tracking(self, msg: state_msgs.msg.State) -> None:
        # The message always contains everything that is tracked, so replace the list.
        # The IDs are sent as floating point numbers
        self._raw.tracked_objects = [
            TrackedObject(
                tracked_id=int(obj.tracked_id),
                class_id=int(obj.class_id),
                x=obj.position_x,
                y=obj.position_y,
                velocity_x=obj.velocity_x,
                velocity_y=obj.velocity_y,
                confidence=obj.confidence,
                width=obj.width,
            )
            for obj in msg.tracked_objects
        ]
        self._raw.tracking_count += 1
