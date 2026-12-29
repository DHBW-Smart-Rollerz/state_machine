"""The latest message of every topic, without ROS and without any decision."""

from dataclasses import dataclass, field
from typing import Any

# What an input module sends to the statechart: name and values of the event
Event = tuple[str, dict[str, Any]]


@dataclass(frozen=True, slots=True)
class TrackedObject:
    """A sign or an object that the tracking has found.

    Seen from Smarty, x points forward and y to the left. The velocity is relative to
    Smarty, so a static obstacle seems to come closer while we drive.
    """

    tracked_id: int
    class_id: int  # value of OBJECTS or SIGNS in smarty_utils.enums
    x: float  # mm
    y: float  # mm
    velocity_x: float  # mm/s
    velocity_y: float  # mm/s
    confidence: float  # 0 to 1
    width: float  # mm


@dataclass(frozen=True, slots=True)
class CrossingLine:
    """A line across a lane at an intersection, both ends in mm like above."""

    line_type: int  # value of CrossingLineType
    x1: float
    y1: float
    x2: float
    y2: float
    confidence: float  # 0 to 1


@dataclass(slots=True)
class RawData:
    """Written by the subscribers, read by the input modules in every tick.

    None means that no message has arrived yet.
    """

    rc_state: int | None = None  # value of RemoteState
    drive_mode: int | None = None  # value of DriveMode
    velocity: float | None = None  # measured speed in m/s
    # True as long as the button is pressed
    ready_button: bool = False
    mode_clear_button: bool = False
    stop_button: bool = False
    # Centre of each lane as polynomial y(x) in metres, highest power first
    right_path: tuple[float, ...] | None = None
    left_path: tuple[float, ...] | None = None
    # Counts the messages with a path. So it can be noticed that no new ones arrive
    path_count: int = 0
    # Everything the tracking sees at the moment, and the number of its messages
    tracked_objects: list[TrackedObject] = field(default_factory=list)
    tracking_count: int = 0
    # All lines of the intersection ahead, and the number of the messages
    crossing_lines: list[CrossingLine] = field(default_factory=list)
    crossing_count: int = 0
    # Distance to the start line in mm, and the number of the messages
    start_line_distance: float | None = None
    start_line_count: int = 0

    # --- Parking ---
    parking_state: str = ""  # what the parking node is doing, see teams.py
    parking_state_count: int = 0
    # How far the parking spot is to the left of Smarty, in mm
    parking_target_y: float | None = None

    # --- Navigation ---
    # Last answer to the question for a route, and the number of answers
    route_found: bool = False
    route_count: int = 0
    # ID of the landmark that was passed last, and how many were passed so far
    passed_landmark: int | None = None
    landmark_count: int = 0
    # IDs of all landmarks in the map
    known_landmarks: frozenset[int] = frozenset()
    turning: str = "off"  # "left", "right" or "off"
