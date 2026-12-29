"""Everything the statechart needs to know about the outside world."""

from dataclasses import dataclass
from typing import Literal

Mode = Literal["free_drive", "obstacle", "mapping", "navigation"]
Lane = Literal["right", "left"]
Element = Literal[
    "intersection",
    "static_obstacle",
    "dynamic_obstacle",
    "barred_area",
    "crosswalk",
    "parking_zone",
]


@dataclass(slots=True)
class Sensors:
    """Fields that the guards in smarty.yaml read as ``sensors.<name>``.

    Only things that last belong here ("the left lane is clear"). Something that
    happens once ("intersection detected") is sent as an event instead.

    The input modules set the fields in every tick, before the statechart decides. The
    initial values are the cautious ones: a manoeuvre into the left lane is only
    allowed once the lane was checked, so ``left_lane_clear`` starts with False.

    ``slots`` makes a misspelled field raise an AttributeError when it is set. Without
    it Python would silently create a new field that no guard ever reads.
    """

    # --- Set by input/controls.py ---
    # Mode selected with the button, None until the first one is received
    mode: Mode | None = None
    # The remote control is taking over
    remote_active: bool = False
    # Seconds since Smarty came to a standstill, 0.0 while driving
    standstill_time: float = 0.0

    # --- Set by input/environment.py ---
    # Lane that Smarty is completely in, None while changing lanes
    lane: Lane | None = "right"
    # Next element ahead of or beside Smarty. They never overlap on the track, so one
    # field is enough
    element: Element | None = None
    # Smarty is beside the element or already in it. Tells the statechart after RC_MODE
    # whether to start a manoeuvre from the beginning or to finish it
    at_element: bool = False
    # Right lane ahead of and beside Smarty is clear
    right_lane_clear: bool = True
    # Both are only True once they were checked for long enough and found clear
    left_lane_clear: bool = False
    no_oncoming_traffic: bool = False
    # Between the start and the end sign of the expressway
    on_expressway: bool = False
    # Solid centre line, overtaking is not allowed
    no_passing: bool = False
    # A dynamic obstacle is ahead of Smarty
    obstacle_ahead: bool = False
    # An obstacle has priority at the intersection
    obstacle_has_priority: bool = False
    # A pedestrian is at or on the crosswalk
    pedestrian_detected: bool = False
    # The pedestrian has left the crosswalk
    pedestrian_cleared: bool = False
    # Distance in mm from the front edge to the stop line, crosswalk, barred area or
    # obstacle. Not read by the statechart, only by the output to brake in time
    distance: float | None = None
    # Centre of each lane as polynomial y(x) in metres, coefficients with the highest
    # power first. None if it is unknown. Also only read by the output, to steer
    right_path: tuple[float, ...] | None = None
    left_path: tuple[float, ...] | None = None

    # --- Set by input/teams.py ---
    # Highest landmark ID that is known so far
    last_landmark: int = 0
