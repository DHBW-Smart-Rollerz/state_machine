"""Translates the driving orders of the statechart into lane, speed and direction.

The statechart only says what to do, e.g. ``output.drive('stop_at_line')``. What that
means for the car is defined in one place here, in the table of ``build_orders``.
"""

from dataclasses import dataclass
from enum import Enum, auto
from math import inf
from typing import Literal

Direction = Literal["straight", "left", "right"]
# "both" allows both lanes (Free Drive). The path planning decides how to use them
TargetLane = Literal["right", "left", "both"]


@dataclass(frozen=True, slots=True)
class DrivingSettings:
    """Values to be tuned on the track, speeds in m/s and distances in mm.

    The defaults are starting values from the old state machine.
    """

    # --- Speeds ---
    start_box_speed: float = 0.2
    free_drive_speed: float = 1.0
    right_lane_speed: float = 0.5
    # Trial value. Dynamic obstacles drive up to 0.6 m/s according to the rules
    left_lane_speed: float = 0.5
    change_lane_speed: float = 0.2
    # TODO: Placeholder, the team still has to decide how fast the expressway is
    expressway_speed: float = 0.5
    # Slow, for everything in front of and inside intersections and crosswalks
    slow_speed: float = 0.1
    # Upper limit while following a dynamic obstacle
    follow_speed: float = 0.3
    # Required by the rules: at most 0.3 m/s in RC mode
    remote_speed: float = 0.3
    # Sign "30" at a scale of 1:10
    speed_limit: float = 0.83

    # Point of the path that the lateral control aims at, in mm from the origin of the
    # path. Larger is smoother, but cuts curves. The control itself assumes that the
    # front axle is at 260 mm
    lookahead: float = 0.0

    # --- Distances from the front edge of Smarty ---
    # Rules: stand at most 150 mm before a stop line or a crosswalk
    line_gap: float = 80.0
    # Leaves room to steer around an obstacle or a barred area
    obstacle_gap: float = 400.0
    # Rules: stay more than 300 mm behind an obstacle in the no-passing zone
    follow_gap: float = 300.0
    # How strongly to react to the distance: speed in m/s per metre beyond follow_gap
    follow_gain: float = 2.0


class Behaviour(Enum):
    """How the speed of an order depends on ``sensors.distance``."""

    CONSTANT = auto()  # does not depend on it
    STOP = auto()  # approach, then stand still in front of something
    FOLLOW = auto()  # keep the distance to something that moves


@dataclass(frozen=True, slots=True)
class DrivingOrder:
    """One row of the table: what a driving order means."""

    # Lane to follow, None to steer straight ahead without looking at the lanes
    lane: TargetLane | None
    # Speed in m/s. For STOP and FOLLOW the highest speed, it is reduced if needed
    speed: float
    # Direction at the intersection
    direction: Direction = "straight"
    behaviour: Behaviour = Behaviour.CONSTANT
    # Only for STOP: distance in mm at which Smarty has to stand
    gap: float = 0.0
    # The remote control steers, we only provide the highest speed
    remote: bool = False


@dataclass(frozen=True, slots=True)
class DrivingCommand:
    """What the car has to do in this tick."""

    lane: TargetLane | None
    speed: float
    direction: Direction
    remote: bool


def build_orders(s: DrivingSettings) -> dict[str, DrivingOrder]:
    """Create the table of all driving orders used in smarty.yaml.

    Args:
        s: The speeds and distances to use.

    Returns:
        The meaning of every order, by name.
    """
    stop, follow = Behaviour.STOP, Behaviour.FOLLOW
    return {
        # --- Stand still. The rules forbid steering when the remote control takes
        # over, therefore straight ahead ---
        "stand_still": DrivingOrder(None, 0.0),
        "brake_immediately": DrivingOrder(None, 0.0),
        # --- Drive along the track ---
        "straight": DrivingOrder(None, s.start_box_speed),
        "both_lanes": DrivingOrder("both", s.free_drive_speed),
        "right_lane": DrivingOrder("right", s.right_lane_speed),
        "left_lane": DrivingOrder("left", s.left_lane_speed),
        "change_lane_left": DrivingOrder("left", s.change_lane_speed),
        "change_lane_right": DrivingOrder("right", s.change_lane_speed),
        "expressway": DrivingOrder("right", s.expressway_speed),
        # --- Intersection and crosswalk ---
        "slow_down": DrivingOrder("right", s.slow_speed),
        "cross_straight": DrivingOrder("right", s.slow_speed),
        "cross_left": DrivingOrder("right", s.slow_speed, "left"),
        "cross_right": DrivingOrder("right", s.slow_speed, "right"),
        "drive_over_crosswalk": DrivingOrder("right", s.slow_speed),
        # --- Stop in front of something ---
        "stop_at_line": DrivingOrder(
            "right", s.slow_speed, behaviour=stop, gap=s.line_gap
        ),
        "stop_before_crosswalk": DrivingOrder(
            "right", s.slow_speed, behaviour=stop, gap=s.line_gap
        ),
        "wait_before_obstacle": DrivingOrder(
            "right", s.slow_speed, behaviour=stop, gap=s.obstacle_gap
        ),
        "wait_before_barred_area": DrivingOrder(
            "right", s.slow_speed, behaviour=stop, gap=s.obstacle_gap
        ),
        # --- Drive behind a dynamic obstacle ---
        "follow": DrivingOrder("right", s.follow_speed, behaviour=follow),
        # --- The remote control drives ---
        "remote_limited": DrivingOrder(None, s.remote_speed, remote=True),
        "remote_unlimited": DrivingOrder(None, inf, remote=True),
        # TODO: Placeholders, stand still until this is clarified with the parking team
        "search_parking_spot": DrivingOrder("right", 0.0),
        "park": DrivingOrder(None, 0.0),
        "leave_parking_spot": DrivingOrder("right", 0.0),
        # TODO: Placeholders, stand still until clarified with the navigation team
        "record_map": DrivingOrder("right", 0.0),
        "follow_route": DrivingOrder("right", 0.0),
        "explore_track": DrivingOrder("right", 0.0),
    }


class DrivingOrders:
    """Remembers the current order and calculates the command for every tick.

    The statechart gives an order only once, when it enters a state. The speed may
    change afterwards, e.g. while braking, so ``update`` has to be called in every tick.
    """

    def __init__(self, settings: DrivingSettings | None = None):
        """Create the table and stand still until the first order.

        Args:
            settings: The speeds and distances, None for the defaults.
        """
        self._settings = settings or DrivingSettings()
        self._orders = build_orders(self._settings)
        self._order = self._orders["stand_still"]
        # Smarty has reached the place to stop at, see _stop_speed
        self._arrived = False

    def start(self, name: str) -> None:
        """Change to another driving order.

        Args:
            name: Name of the order in smarty.yaml.

        Raises:
            KeyError: If the order is not in the table.
        """
        self._order = self._orders[name]
        self._arrived = False

    def update(
        self, distance: float | None, *, limit_active: bool = False
    ) -> DrivingCommand:
        """Calculate what to do in this tick.

        Args:
            distance: Distance in mm from the front edge to the stop line, crosswalk,
                barred area or obstacle, None if it is unknown.
            limit_active: Smarty is in a zone with a speed limit.

        Returns:
            The command for the current order.
        """
        order = self._order
        if order.behaviour is Behaviour.STOP:
            speed = self._stop_speed(distance)
        elif order.behaviour is Behaviour.FOLLOW:
            speed = self._follow_speed(distance)
        else:
            speed = order.speed

        # The remote control has its own limit, and none at all in debug mode
        if limit_active and not order.remote:
            speed = min(speed, self._settings.speed_limit)
        return DrivingCommand(order.lane, speed, order.direction, order.remote)

    def _stop_speed(self, distance: float | None) -> float:
        """Approach slowly, then stand still until the next order."""
        if distance is None:
            # We do not know how far it is. Standing too early is better than driving
            # over the line. Not final: go on as soon as the distance is known again
            return 0.0
        if distance <= self._order.gap:
            # Remember it. Otherwise Smarty would start again whenever a noisy distance
            # is a bit too large, which also restarts the time at standstill
            self._arrived = True
        return 0.0 if self._arrived else self._order.speed

    def _follow_speed(self, distance: float | None) -> float:
        """Drive faster the further away the obstacle is, stand still at follow_gap."""
        if distance is None:
            return 0.0
        too_far = (distance - self._settings.follow_gap) / 1000  # mm -> m
        speed = self._settings.follow_gain * too_far
        return max(0.0, min(speed, self._order.speed))
