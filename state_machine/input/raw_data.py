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
    # Everything the tracking sees at the moment
    tracked_objects: list[TrackedObject] = field(default_factory=list)
