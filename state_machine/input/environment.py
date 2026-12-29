"""Step 2: what is on the track: lanes, zones, obstacles and other elements."""

import math
from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import Literal

import numpy as np
from smarty_utils.enums import OBJECTS, SIGNS, CrossingLineType

from state_machine.input.raw_data import CrossingLine, Event, RawData, TrackedObject
from state_machine.logic.sensors import Element, Lane, Sensors

# None of these elements exists on an expressway. If we see one of their signs, we must
# have missed the sign at the end of the expressway
NOT_ON_EXPRESSWAY = (
    SIGNS.STOP,
    SIGNS.GIVE_WAY,
    SIGNS.CROSSWALK,
    SIGNS.PRIORITY_ONCOMING_TRAFFIC,
    SIGNS.PARKING,
)
# Dynamic obstacles must not be overtaken in front of these signs
NO_OVERTAKING_NEAR = {
    SIGNS.STOP.value,
    SIGNS.GIVE_WAY.value,
    SIGNS.PRIORITY.value,
    SIGNS.TURN_LEFT.value,
    SIGNS.TURN_RIGHT.value,
    SIGNS.CROSSWALK.value,
    SIGNS.PRIORITY_ONCOMING_TRAFFIC.value,
    SIGNS.NO_OVERTAKING.value,
}
# States in which the obstacle may leave the image, although it is still there: Smarty
# pulls out, or the remote control drives anywhere
OBSTACLE_OUT_OF_SIGHT = {"STATIC_OBSTACLE", "DO_LEFT", "DO_PASS", "BA_PASS", "RC_MODE"}
ELEMENT_STATES = {"INTERSECTION", "BARRED_AREA", "CROSSWALK"}
# States in which Smarty leaves the lane to park, or is not back in it yet
PARKING_MANOEUVRE = {"PK_ENTER", "PK_PARKED", "PK_EXIT"}
# States in which Smarty is in the left lane and waits for the event to return, and the
# name of that event
RETURN_EVENTS = {
    "SO_PASS": "obstacle_passed",
    "DO_PASS": "obstacle_passed",
    "BA_PASS": "barred_area_passed",
}

# Where a pedestrian is, seen from Smarty
Side = Literal["right", "road", "left"]
IntersectionType = Literal["stop_line", "give_way_line", "no_line"]

INTERSECTION_SIGNS: dict[int, IntersectionType] = {
    SIGNS.STOP.value: "stop_line",
    SIGNS.GIVE_WAY.value: "give_way_line",
    SIGNS.PRIORITY.value: "no_line",
}
# Only the lines in front of Smarty, the others belong to the other roads
INTERSECTION_LINES: dict[int, IntersectionType] = {
    CrossingLineType.EGO_SOLID.value: "stop_line",
    CrossingLineType.EGO_DOTTED.value: "give_way_line",
}
TURN_SIGNS: dict[int, Lane] = {
    SIGNS.TURN_LEFT.value: "left",
    SIGNS.TURN_RIGHT.value: "right",
}


@dataclass(frozen=True, slots=True)
class EnvironmentSettings:
    """Values to be tuned on the track."""

    # Without a new path for this long the old one is not used any more, in seconds.
    # Smarty then stands still instead of driving blindly
    path_timeout: float = 0.5
    # The same for the tracked objects. The left lane then no longer counts as clear
    tracking_timeout: float = 0.5
    # From the origin of all coordinates to the front edge of Smarty, in mm
    # TODO: Placeholder, measure it. The lateral control expects the front axle at
    # 260 mm, but the old state machine assumed that the axle is the origin
    front_offset: float = 260.0
    # Smarty is completely in a lane if its centre is at most this far away from the
    # centre of the lane, in mm. Half of the space beside the car: (400 - 200) / 2
    # TODO: 200 mm is an assumed width of the car, measure it
    lane_tolerance: float = 100.0
    # Signs further away than this are ignored, in mm
    speed_limit_distance: float = 500.0
    expressway_distance: float = 800.0
    no_passing_distance: float = 800.0

    # --- Obstacles, all distances in mm from the origin ---
    lane_width: float = 400.0
    # An obstacle has to reach this far into a lane to count, because boxes may stand
    # right beside the track and the measured position is not exact
    lane_overlap: float = 50.0
    # Obstacles in the right lane are reported from here on
    obstacle_distance: float = 900.0
    # An obstacle closer than this may be hidden below the image
    blind_distance: float = 400.0
    # A dynamic obstacle further away than this has driven off. While passing, Smarty
    # also stays in the left lane if the next obstacle is closer than this, because
    # there is no room to return in between
    lost_distance: float = 1500.0
    # Driven this far beyond the front of the obstacle, Smarty may return to the right.
    # Has to cover the length of the obstacle and the part of Smarty behind the origin.
    # But if it is too long, we hit an obstacle in the left lane that stands 1000 mm
    # behind the first one
    pass_distance: float = 600.0
    # Faster than this is a dynamic obstacle, in mm/s, if it lasts for moving_time in
    # seconds. The tracking needs a moment until its speeds are right
    moving_speed: float = 150.0
    moving_time: float = 1.0
    # Faster obstacles are only followed, in mm/s. Must not be more than the speed of
    # changing lanes, otherwise the obstacle hits us from behind when we return
    overtaking_speed: float = 220.0
    # The left lane is clear if nothing was closer than this for the given seconds
    left_lane_distance: float = 2500.0
    left_lane_time: float = 3.0
    # A standing obstacle in the left lane only matters up to this far behind the one we
    # want to pass. According to the rules there are at least 1000 mm between them
    obstacle_spacing: float = 1000.0
    # Return to the right earlier if something in the left lane is this close to the
    # front edge, but only if Smarty is at least early_return_distance beyond the front
    # of what it passes
    return_distance: float = 450.0
    early_return_distance: float = 300.0

    # --- Barred area and crosswalk, all distances in mm ---
    # Only their signs are detected. According to the rules an element begins 300 to
    # 500 mm behind its sign, so it begins at the first value at the earliest and at the
    # sum of both at the latest
    element_distance: float = 800.0  # signs further away than this are ignored
    sign_to_element: float = 300.0
    sign_tolerance: float = 200.0
    barred_area_length: float = 2000.0  # the longest one that the rules allow
    # Oncoming traffic is only checked from here on, seen from the origin. Further away
    # we cannot see the end of a long barred area, somebody could still be in there
    barred_check_distance: float = 800.0
    crosswalk_length: float = 400.0
    # From the origin to the rear edge of Smarty
    # TODO: Placeholder, measure it together with front_offset
    rear_offset: float = 100.0
    # Decide this far before a crosswalk or an intersection, seen from the front edge.
    # The later we decide whether to stop, the longer we can look for pedestrians and
    # signs. Has to be more than line_gap in output/driving_orders.py
    decision_distance: float = 200.0
    # Seconds that the road has to be empty after all pedestrians have crossed it
    pedestrian_clear_time: float = 0.5
    # If we do not know whether they have crossed, wait until Smarty has been standing
    # and the road has been empty for this many seconds
    pedestrian_patience: float = 8.0

    # --- Intersection, all distances in mm ---
    # Signs and lines further away than this are ignored
    intersection_distance: float = 600.0
    turn_sign_distance: float = 500.0
    line_distance: float = 800.0
    # The sign for a mandatory turn stands 150 to 250 mm before the line
    turn_sign_to_line: float = 150.0
    turn_sign_tolerance: float = 100.0
    # Lines older than this in seconds, or less certain than this, are ignored
    line_timeout: float = 0.5
    line_confidence: float = 0.5
    # From the line until Smarty is on the next road
    crossing_length: float = 1000.0
    # Obstacles this close to the centre of the intersection may have priority. Moving
    # ones already from further away, because we cross slowly
    priority_distance: float = 750.0
    priority_distance_moving: float = 1500.0
    # The intersection has to be clear for this many seconds
    priority_clear_time: float = 0.5
    # An obstacle that stands for this many seconds seems to wait for us
    priority_patience: float = 10.0

    # --- Parking zone and start line, all distances in mm ---
    # If False, Smarty drives through the parking zone like on any other road
    # TODO: Set it to True as soon as the parking works. Until then the parking orders
    # in output/driving_orders.py stand still, Smarty would never leave the zone again
    parking_enabled: bool = False
    # A start line further away than this is ignored
    start_line_distance: float = 1000.0
    # Shorter than any lap. After crossing the line Smarty has to drive this far before
    # it counts again. Counting it twice would end the mission a lap too early
    min_lap_length: float = 5000.0


class Watchdog:
    """Notices that no new messages of a topic arrive any more."""

    def __init__(self, timeout: float):
        """Start without a message.

        Args:
            timeout: Messages older than this are too old, in seconds.
        """
        self._timeout = timeout
        self._count = 0
        self._time = -math.inf

    def is_fresh(self, count: int, time: float) -> bool:
        """Check whether the last message is new enough.

        Args:
            count: Number of messages that have arrived so far.
            time: Current time in seconds.
        """
        if count != self._count:
            self._count = count
            self._time = time
        return time - self._time <= self._timeout


class Zone:
    """A part of the track between two signs, e.g. a speed limit.

    It begins as soon as the first sign is close, but only ends when Smarty has reached
    the second one. Otherwise we would already overtake in front of the end sign, where
    the centre line is still solid.
    """

    def __init__(
        self,
        begin: SIGNS,
        end: SIGNS,
        distance: float,
        *,
        impossible: Iterable[SIGNS] = (),
    ):
        """Start outside of the zone.

        Args:
            begin: Sign at the beginning.
            end: Sign at the end.
            distance: Signs further away than this are ignored, in mm.
            impossible: Signs that never stand in the zone. They end it at once, in case
                the end sign was missed.
        """
        self._impossible = {sign.value for sign in impossible}
        self._begin = begin.value
        self._end = end.value
        self._distance = distance
        self.active = False
        # Readings of the distance counter at both signs, if they were seen
        self._begins_at = -math.inf
        self._ends_at: float | None = None

    def reset(self) -> None:
        """Forget everything, a new attempt starts."""
        self.active = False
        self._begins_at = -math.inf
        self._ends_at = None

    def update(self, objects: list[TrackedObject], driven: float) -> None:
        """Look for both signs.

        Args:
            objects: Everything the tracking sees at the moment.
            driven: Reading of the distance counter in mm.
        """
        near = {obj.class_id: obj for obj in objects if _is_ahead(obj, self._distance)}
        # The sign leaves the image before we reach it. So remember where it stands, and
        # correct it as long as it is visible
        if self._end in near:
            self._ends_at = driven + near[self._end].x
        if self._begin in near:
            self._begins_at = driven + near[self._begin].x
            self.active = True
        if self._impossible & near.keys():
            self.active = False
            self._ends_at = None
        elif self._ends_at is not None and driven >= self._ends_at:
            # The next zone may begin where this one ends, then both signs stand next to
            # each other. According to the rules it is that or at least 500 mm
            self.active = self._begins_at > self._ends_at - 250
            self._ends_at = None


class MotionFilter:
    """Finds out which objects move on their own.

    The tracking measures speeds relative to Smarty and starts each of them at 0, so a
    new object seems to drive as fast as we do. So only a speed that lasts counts.
    """

    def __init__(self, speed: float, duration: float):
        """Start without any object.

        Args:
            speed: Faster than this is moving, in mm/s.
            duration: How long it has to last, in seconds.
        """
        self._speed = speed
        self._duration = duration
        # By tracked_id: whether the object is fast, and since when
        self._objects: dict[int, tuple[bool, float]] = {}

    def update(self, objects: list[TrackedObject], own: float, time: float) -> None:
        """Look at the current speeds.

        Args:
            objects: All obstacles that are visible.
            own: Speed of Smarty in mm/s.
            time: Current time in seconds.
        """
        before = self._objects
        self._objects = {}
        for obj in objects:
            is_fast = abs(obj.velocity_x + own) > self._speed
            was_fast, since = before.get(obj.tracked_id, (is_fast, time))
            self._objects[obj.tracked_id] = (
                is_fast,
                since if is_fast == was_fast else time,
            )

    def is_moving(self, obj: TrackedObject, time: float) -> bool:
        """Check whether it is certain that the object moves."""
        is_fast, since = self._objects[obj.tracked_id]
        return is_fast and time - since >= self._duration

    def is_standing(self, obj: TrackedObject, time: float) -> bool:
        """Check whether it is certain that the object stands still."""
        return self.standing_time(obj, time) >= self._duration

    def standing_time(self, obj: TrackedObject, time: float) -> float:
        """Return for how many seconds the object has not moved along the track."""
        is_fast, since = self._objects[obj.tracked_id]
        return 0.0 if is_fast else time - since


class StartLine:
    """Remembers where the start line is, it leaves the image before we cross it."""

    def __init__(self, max_distance: float, min_lap_length: float):
        """Start without a line.

        Args:
            max_distance: A line further away than this is ignored, in mm.
            min_lap_length: Distance from one crossing to the next, at least, in mm.
        """
        self._max_distance = max_distance
        self._min_lap_length = min_lap_length
        self._count = 0
        self.reset()

    def reset(self) -> None:
        """Forget everything, a new attempt starts."""
        # Reading of the distance counter at the line, None if it was not seen
        self.position: float | None = None
        # The same for the line that was crossed last
        self._last_position = -math.inf
        # The line was crossed, but that was not reported yet
        self.crossed = False

    def update(self, distance: float | None, count: int, driven: float) -> None:
        """Store where the line is, if there is a new message.

        Args:
            distance: Distance in the last message in mm, None if there was none yet.
            count: Number of messages that have arrived so far.
            driven: Reading of the distance counter in mm.
        """
        if count == self._count:
            return
        self._count = count
        if distance is None or not 0 < distance < self._max_distance:
            return
        position = driven + distance
        if position - self._last_position >= self._min_lap_length:
            self.position = position

    def cross(self) -> None:
        """Remember that Smarty has crossed the line."""
        if self.position is not None:
            self._last_position = self.position
        self.position = None
        self.crossed = True


@dataclass(slots=True)
class Obstacle:
    """The next obstacle in the right lane, remembered until Smarty has passed it."""

    tracked_id: int
    position: float  # reading of the distance counter at its front, in mm
    speed: float  # mm/s, 0 if it is static
    dynamic: bool


@dataclass(frozen=True, slots=True)
class Hint:
    """A sign or line that tells where an element begins."""

    name: Element
    distance: float  # mm from the origin to the earliest place where it can begin
    tolerance: float  # mm, it may begin this much later
    length: float  # mm
    reliable: bool = True  # False if it is probably only guessed by the tracking


@dataclass(slots=True)
class TrackElement:
    """The next element of the track, remembered until Smarty has passed it."""

    name: Element
    start: float  # reading of the distance counter where it begins at the earliest
    tolerance: float  # mm, it may begin this much later
    length: float  # mm
    # The statechart has entered the state of the element
    entered: bool = False
    # The statechart is finished with it, although we have not passed it yet. This
    # happens at the crosswalk: LANE_FOLLOW is what drives over it after stopping
    done: bool = False
    # Only for intersections: what the sign and the line say, None if not seen
    sign: IntersectionType | None = None
    line: IntersectionType | None = None
    # Mandatory direction, None for straight ahead
    direction: Lane | None = None
    direction_reported: bool = False

    def intersection_type(self) -> IntersectionType:
        """Return the type of the intersection.

        The sign is easier to recognize than the pattern of the line. Without a sign it
        is priority to the right, according to the rules with a give-way line.
        """
        return self.sign or self.line or "give_way_line"


@dataclass(slots=True)
class PedestrianWatch:
    """Remembers which pedestrians were at the crosswalk and who has crossed it.

    A pedestrian who is no longer visible has not necessarily left: close to the
    crosswalk the waiting areas are beside the image. So only those count as gone who
    were seen on the other side.
    """

    # By tracked_id: side where the pedestrian was seen first, and last
    first: dict[int, Side] = field(default_factory=dict)
    last: dict[int, Side] = field(default_factory=dict)
    road_used_at: float = -math.inf

    def update(self, seen: dict[int, Side], time: float) -> None:
        """Store where the visible pedestrians are."""
        if "road" in seen.values():
            self.road_used_at = time
        self.last |= seen
        for tracked_id, side in seen.items():
            if side != "road":
                self.first.setdefault(tracked_id, side)

    def have_crossed(self) -> bool:
        """Check whether everybody is on the other side."""
        return bool(self.last) and all(
            side != "road" and side != self.first[tracked_id]
            for tracked_id, side in self.last.items()
        )


class Environment:
    """Translates what the cameras see into fields and events for the statechart."""

    def __init__(self, raw: RawData, settings: EnvironmentSettings | None = None):
        """Start without knowing anything about the track.

        Args:
            raw: The latest messages.
            settings: Thresholds, None for the defaults.
        """
        self._raw = raw
        self._settings = settings or EnvironmentSettings()
        s = self._settings
        self._path_watchdog = Watchdog(s.path_timeout)
        self._tracking_watchdog = Watchdog(s.tracking_timeout)
        # Distance counter in mm, and the length of the current tick in seconds
        self._driven = 0.0
        self._tick_length = 0.0
        self._last_time: float | None = None

        self._motion = MotionFilter(s.moving_speed, s.moving_time)
        self._obstacle: Obstacle | None = None
        # When something was last in the left lane, None before the first look
        self._left_blocked_at: float | None = None
        # How far ahead the left lane is free, in mm from the origin
        self._left_free = math.inf
        self._element: TrackElement | None = None
        self._pedestrians = PedestrianWatch()
        self._line_watchdog = Watchdog(s.line_timeout)
        # Line that was used last, see _find_line
        self._last_line: CrossingLine | None = None
        # When an obstacle with priority was last seen
        self._priority_at = -math.inf
        # Reading of the distance counter where the parking zone begins, None if there
        # is none. The rules do not say how long it is
        self._parking_zone: float | None = None
        # Smarty has started to park and is not back in LANE_FOLLOW yet
        self._parking = False
        self._start_line = StartLine(s.start_line_distance, s.min_lap_length)

        self._speed_limit = Zone(
            SIGNS.SPEED_LIMIT_30, SIGNS.SPEED_LIMIT_30_LIFTED, s.speed_limit_distance
        )
        self._expressway = Zone(
            SIGNS.FAST_TRACK,
            SIGNS.FAST_TRACK_LIFTED,
            s.expressway_distance,
            impossible=NOT_ON_EXPRESSWAY,
        )
        # TODO: Nobody detects the solid centre line yet, so the signs have to be enough
        self._no_passing = Zone(
            SIGNS.NO_OVERTAKING, SIGNS.NO_OVERTAKING_LIFTED, s.no_passing_distance
        )

    def tick(self, sensors: Sensors, active: set[str], time: float) -> list[Event]:
        """Set the fields of the statechart and collect the events of this tick.

        Args:
            sensors: The fields to set.
            active: Names of the active states.
            time: Current time in seconds.

        Returns:
            The events that happened since the last tick.
        """
        self._count_distance(time)
        self._update_lanes(sensors, time)
        fresh = self._tracking_watchdog.is_fresh(self._raw.tracking_count, time)
        # Without objects or paths we cannot know whether a lane is clear
        can_see = fresh and None not in (sensors.right_path, sensors.left_path)
        objects = self._raw.tracked_objects if fresh else []
        events = self._update_start_line(active)
        self._update_parking_zone(objects, active)
        events += self._update_zones(sensors, active)
        self._update_element(objects, active, time)
        self._update_obstacles(sensors, objects, active, time)
        self._update_clearance(sensors, objects, time, can_see=can_see)
        self._update_pedestrians(sensors, objects, time, can_see=can_see)
        self._update_priority(sensors, objects if fresh else None, time)
        events += self._report_next(sensors, active)
        return events

    def _count_distance(self, time: float) -> None:
        """Add up how far Smarty has driven."""
        if self._last_time is not None:
            self._tick_length = time - self._last_time
        self._last_time = time
        self._driven += self._own_speed() * self._tick_length

    def _own_speed(self) -> float:
        """Return the measured speed of Smarty in mm/s."""
        return (self._raw.velocity or 0.0) * 1000  # m/s -> mm/s

    def _update_zones(self, sensors: Sensors, active: set[str]) -> list[Event]:
        """Look for the signs of all zones and report changes to the statechart."""
        for zone in (self._speed_limit, self._expressway, self._no_passing):
            if "ARMED" in active:
                zone.reset()
            elif not self._parking:
                # In a parking spot we may look at the signs of another road
                zone.update(self._raw.tracked_objects, self._driven)
        sensors.no_passing = self._no_passing.active
        sensors.on_expressway = self._expressway.active

        # Compare with the active states instead of reporting every sign once. So
        # nothing is lost if a sign appears while the statechart cannot react to it,
        # e.g. the expressway during an overtaking manoeuvre
        events: list[Event] = []
        if self._speed_limit.active and "NO_LIMIT" in active:
            events.append(("speed_limit_detected", {}))
        if not self._speed_limit.active and "LIMIT_ACTIVE" in active:
            events.append(("speed_limit_ended", {}))
        if self._expressway.active and "LANE_FOLLOW" in active:
            events.append(("expressway_detected", {}))
        if not self._expressway.active and "EXPRESSWAY" in active:
            events.append(("expressway_ended", {}))
        return events

    def _update_lanes(self, sensors: Sensors, time: float) -> None:
        """Pass on the paths and find out which lane Smarty is in."""
        if self._path_watchdog.is_fresh(self._raw.path_count, time):
            sensors.right_path = _usable(self._raw.right_path)
            sensors.left_path = _usable(self._raw.left_path)
        else:
            sensors.right_path = sensors.left_path = None
        sensors.lane = self._current_lane(sensors)

    def _current_lane(self, sensors: Sensors) -> Lane | None:
        """Return the lane Smarty is completely in, None in between or if unknown."""
        in_right = self._is_centred(sensors.right_path)
        in_left = self._is_centred(sensors.left_path)
        # Both at once is impossible, then the paths must be wrong
        if in_right == in_left:
            return None
        return "right" if in_right else "left"

    def _is_centred(self, path: tuple[float, ...] | None) -> bool:
        """Check whether the centre of the lane runs close enough to Smarty."""
        if path is None:
            return False
        # Smarty is at x = 0, y = 0. So y(0) is how far the centre is to the left of us
        offset = abs(float(np.polyval(path, 0.0))) * 1000  # m -> mm
        return offset <= self._settings.lane_tolerance

    # ---------------------------------------------------------------------------
    # What comes next
    # ---------------------------------------------------------------------------

    def _report_next(self, sensors: Sensors, active: set[str]) -> list[Event]:
        """Set the fields of the next element or obstacle and send its events."""
        element, obstacle = self._select_next(active)
        sensors.element = sensors.distance = None
        sensors.at_element = sensors.obstacle_ahead = False
        start = None
        distance = 0.0
        if element is not None:
            sensors.element = element.name
            start = element.start
        elif obstacle is not None:
            dynamic = obstacle.dynamic
            sensors.element = "dynamic_obstacle" if dynamic else "static_obstacle"
            start = obstacle.position
        elif self._settings.parking_enabled and self._parking_zone is not None:
            sensors.element = "parking_zone"
            start = self._parking_zone
        if start is not None:
            distance = start - self._driven - self._settings.front_offset
            sensors.distance = max(0.0, distance)
            sensors.at_element = distance <= 0
            sensors.obstacle_ahead = (
                sensors.element == "dynamic_obstacle" and distance > 0
            )
        if sensors.element == "parking_zone":
            # Here it means that Smarty is in a parking spot, not only in the zone. The
            # remote control may have brought it back to the right lane already
            sensors.at_element = self._parking and sensors.lane != "right"

        # All events depend on the active state instead of being sent once. So none can
        # get lost, and Smarty never gets stuck in a state
        events: list[Event] = []
        if "LANE_FOLLOW" in active and (element or (obstacle and distance > 0)):
            events.append((f"{sensors.element}_detected", {}))
        if sensors.element == "parking_zone" and active >= {"LANE_FOLLOW", "PARK_OPEN"}:
            events.append(("parking_zone_detected", {}))
        if "PK_SEARCH" in active and self._parking_zone is None:
            # The parking team should report this. But if they do not, Smarty would
            # drive on in PK_SEARCH and ignore the next stop line
            events.append(("parking_zone_exited", {}))
        if self._can_return():
            events += [(RETURN_EVENTS[s], {}) for s in active & RETURN_EVENTS.keys()]
        if "CW_APPROACH" in active and (
            sensors.pedestrian_detected
            or sensors.element != "crosswalk"
            or distance <= self._settings.decision_distance
        ):
            events.append(("waiting_areas_checked", {}))
        if "CW_PASS" in active and self._element is None:
            events.append(("crosswalk_passed", {}))
        return events + self._report_intersection(active, distance)

    def _report_intersection(self, active: set[str], distance: float) -> list[Event]:
        """Send the events of an intersection."""
        element = self._element
        if element is None or element.name != "intersection":
            # We have left it. X_APPROACH only gets here if the remote control has
            # driven over it, then there is nothing left to stop for
            if active & {"X_CROSS", "FD_CROSS"}:
                return [("intersection_exited", {})]
            if "X_APPROACH" in active:
                return [("intersection_type_detected", {"type": "no_line"})]
            return []
        if "FD_DRIVE" in active:
            return [("intersection_detected", {})]
        events: list[Event] = []
        if "X_APPROACH" in active:
            # The turn sign first, because the type ends the approach
            if element.direction is not None and not element.direction_reported:
                element.direction_reported = True
                events.append(("turn_sign_detected", {"direction": element.direction}))
            if distance <= self._settings.decision_distance:
                kind = element.intersection_type()
                events.append(("intersection_type_detected", {"type": kind}))
        return events

    def _select_next(
        self, active: set[str]
    ) -> tuple[TrackElement | None, Obstacle | None]:
        """Return the element or the obstacle, whatever matters now."""
        element, obstacle = self._element, self._obstacle
        if self._parking:
            return None, None
        if element is None or element.done:
            return None, obstacle
        if obstacle is None or active & ELEMENT_STATES:
            return element, None
        # Finish the manoeuvre first, the obstacle is beside us
        passing = active & {"STATIC_OBSTACLE", "DO_LEFT", "DO_PASS"}
        if passing or obstacle.position < element.start:
            return None, obstacle
        return element, None

    def _can_return(self) -> bool:
        """Check whether to change back to the right lane."""
        s = self._settings
        blocked: list[float] = []  # where the things begin that are in the way
        if self._obstacle is not None:
            blocked.append(self._obstacle.position)
        # A barred area right behind an obstacle: stay in the left lane until its end
        if (
            self._element is not None
            and self._element.name == "barred_area"
            and self._element.start - self._driven <= s.lost_distance
        ):
            blocked.append(self._element.start)
        if not blocked:
            return True
        # We do not know how long these things are and expect the worst. But an oncoming
        # obstacle only waits behind the barred area, so this must be the end of it
        must_return = self._left_free - s.front_offset < s.return_distance
        return must_return and self._driven - max(blocked) > s.early_return_distance

    def _update_clearance(
        self,
        sensors: Sensors,
        objects: list[TrackedObject],
        time: float,
        *,
        can_see: bool,
    ) -> None:
        """Find out whether both lanes are clear."""
        s = self._settings
        if self._left_blocked_at is None or not can_see:
            self._left_blocked_at = time
        left_is_clear = time - self._left_blocked_at >= s.left_lane_time

        element, obstacle = self._element, self._obstacle
        barred_ahead = -math.inf  # distance to the barred area
        if element is not None and element.name == "barred_area":
            barred_ahead = element.start - self._driven
        sensors.no_oncoming_traffic = (
            left_is_clear and barred_ahead <= s.barred_check_distance
        )
        # The rules forbid to overtake dynamic obstacles there. So do not even start if
        # we see such a sign further ahead, overtaking takes a long distance
        sign_ahead = any(
            obj.class_id in NO_OVERTAKING_NEAR and _is_ahead(obj, s.left_lane_distance)
            for obj in objects
        )
        forbidden = (
            obstacle is not None
            and obstacle.dynamic
            and (
                obstacle.speed > s.overtaking_speed
                or sensors.no_passing
                or element is not None
                or sign_ahead
            )
        )
        sensors.left_lane_clear = left_is_clear and not forbidden
        # Never return into a barred area
        sensors.right_lane_clear = (
            can_see and obstacle is None and barred_ahead == -math.inf
        )

    # ---------------------------------------------------------------------------
    # Start line and parking zone
    # ---------------------------------------------------------------------------

    def _update_start_line(self, active: set[str]) -> list[Event]:
        """Report when Smarty has crossed the start line."""
        line, raw = self._start_line, self._raw
        line.update(raw.start_line_distance, raw.start_line_count, self._driven)
        if "ARMED" in active:
            line.reset()
        # Measured at the rear edge, so that the lap is complete when Smarty stops
        # after the last one
        rear = self._driven - self._settings.rear_offset
        if line.position is not None and rear >= line.position:
            line.cross()
            if self._parking_zone is not None and self._parking_zone <= self._driven:
                self._parking_zone = None  # still the one of the last lap
        # The line is right behind the start box. We may cross it before the statechart
        # counts the laps, so keep the event until then
        if line.crossed and "IN_MISSION" in active:
            line.crossed = False
            return [("start_line_crossed", {})]
        return []

    def _update_parking_zone(
        self, objects: list[TrackedObject], active: set[str]
    ) -> None:
        """Remember where the parking zone begins, and whether Smarty is parking."""
        s = self._settings
        if "START_BOX" in active or (self._parking and "LANE_FOLLOW" in active):
            # Smarty parks only once per zone, so forget it afterwards
            self._parking = False
            self._parking_zone = None
        if active & PARKING_MANOEUVRE:
            self._parking = True
            if self._parking_zone is None:
                # Ended in the same moment in which the parking spot was found
                self._parking_zone = self._driven
        if self._parking or "START_BOX" in active:
            return

        for obj in objects:
            if obj.class_id == SIGNS.PARKING.value and _is_ahead(
                obj, s.element_distance
            ):
                # Not exact, but it only matters what comes before and what after it
                self._parking_zone = self._driven + obj.x + s.sign_to_element
        # There is no sign at the end. But nothing else is allowed in a parking zone, so
        # it is over as soon as something else follows
        following = [
            start
            for start in (
                self._element and self._element.start,
                self._obstacle and self._obstacle.position,
            )
            if start is not None
        ]
        if self._parking_zone is not None and any(
            start > self._parking_zone for start in following
        ):
            self._parking_zone = None

    # ---------------------------------------------------------------------------
    # Intersection, barred area and crosswalk
    # ---------------------------------------------------------------------------

    def _update_element(
        self, objects: list[TrackedObject], active: set[str], time: float
    ) -> None:
        """Remember where the next element is, from its signs and lines."""
        if "START_BOX" in active:
            # There may be a solid line at the exit of the box, it means nothing
            self._element = None
            return
        element = self._element
        if element is not None:
            if "LANE_FOLLOW" in active and element.entered:
                element.done = True
            if active & ELEMENT_STATES:
                element.entered = True
            if "RC_MODE" in active:
                # Interrupted, the statechart starts it again afterwards
                element.entered = element.direction_reported = False
            end = element.start + element.tolerance + element.length
            if self._driven >= end + self._settings.rear_offset:
                self._element = None
        if self._parking or active & {"X_CROSS", "FD_CROSS"}:
            # Whatever we see now belongs to the other roads
            return

        for obj in objects:
            hint = self._read_sign(obj)
            if hint is not None and self._use_hint(hint):
                self._read_intersection_sign(obj)
        line = self._find_line(time)
        if line is not None:
            length = self._settings.crossing_length
            hint = Hint("intersection", _distance_to(line), 0.0, length)
            if self._use_hint(hint) and self._element is not None:
                self._element.line = INTERSECTION_LINES[line.line_type]

    def _read_sign(self, obj: TrackedObject) -> Hint | None:
        """Return what a sign says about the next element, None if nothing."""
        s = self._settings
        gap, tolerance = s.sign_to_element, s.sign_tolerance
        name: Element
        if obj.class_id == SIGNS.PRIORITY_ONCOMING_TRAFFIC.value:
            name, length, limit = (
                "barred_area",
                s.barred_area_length,
                s.element_distance,
            )
        elif obj.class_id == SIGNS.CROSSWALK.value:
            name, length, limit = "crosswalk", s.crosswalk_length, s.element_distance
        elif obj.class_id in INTERSECTION_SIGNS:
            name, length = "intersection", s.crossing_length
            limit = s.intersection_distance
        elif obj.class_id in TURN_SIGNS:
            name, length = "intersection", s.crossing_length
            limit = s.turn_sign_distance
            gap, tolerance = s.turn_sign_to_line, s.turn_sign_tolerance
        else:
            return None
        if not _is_ahead(obj, limit):
            return None
        # When the sign has left the image, the tracking guesses its position for a
        # while, wrongly if Smarty slows down
        reliable = obj.x > s.blind_distance
        return Hint(name, obj.x + gap, tolerance, length, reliable)

    def _use_hint(self, hint: Hint) -> bool:
        """Create or correct the remembered element.

        Args:
            hint: What a sign or a line says.

        Returns:
            Whether the hint belongs to the remembered element.
        """
        start = self._driven + hint.distance
        element = self._element
        if element is None:
            self._element = TrackElement(hint.name, start, hint.tolerance, hint.length)
            self._pedestrians = PedestrianWatch()
            return True
        if element.name != hint.name:
            return False
        # A line is more exact than a turn sign, and that one than the other signs
        better = hint.tolerance < element.tolerance
        if better or (hint.tolerance == element.tolerance and hint.reliable):
            element.start = start
            element.tolerance = hint.tolerance
        return True

    def _read_intersection_sign(self, obj: TrackedObject) -> None:
        """Remember the type and the direction, the signs leave the image early."""
        if self._element is None:
            return
        if obj.class_id in INTERSECTION_SIGNS:
            self._element.sign = INTERSECTION_SIGNS[obj.class_id]
        elif obj.class_id in TURN_SIGNS:
            self._element.direction = TURN_SIGNS[obj.class_id]

    def _find_line(self, time: float) -> CrossingLine | None:
        """Return the line in front of Smarty, None if there is no new one."""
        s = self._settings
        if not self._line_watchdog.is_fresh(self._raw.crossing_count, time):
            return None
        lines = [
            line
            for line in self._raw.crossing_lines
            if line.line_type in INTERSECTION_LINES
            and line.confidence >= s.line_confidence
            and 0 < _distance_to(line) < s.line_distance
        ]
        line = min(lines, key=_distance_to, default=None)
        # If the crossing detection loses the line, it repeats the last position for a
        # while, although Smarty drives on. We would stop too late, so ignore it
        if line == self._last_line:
            return None
        self._last_line = line
        return line

    def _update_priority(
        self, sensors: Sensors, objects: list[TrackedObject] | None, time: float
    ) -> None:
        """Find out whether to let somebody pass at the intersection.

        Args:
            sensors: The fields to set.
            objects: Everything that is visible, None if the tracking does not work.
            time: Current time in seconds.
        """
        element = self._element
        if element is None or element.name != "intersection":
            self._priority_at = -math.inf
            sensors.obstacle_has_priority = False
            return
        if objects is None or any(
            self._has_priority(
                obj,
                element,
                min(self._motion.standing_time(obj, time), sensors.standstill_time),
            )
            for obj in objects
            if obj.class_id == OBJECTS.VEHICLE.value
        ):
            self._priority_at = time
        sensors.obstacle_has_priority = (
            time - self._priority_at < self._settings.priority_clear_time
        )

    def _has_priority(
        self, obj: TrackedObject, element: TrackElement, waiting: float
    ) -> bool:
        """Check whether we have to let an obstacle pass.

        Only right while Smarty stands at the line, because the sideways speed of all
        objects is wrong while Smarty turns.

        Args:
            obj: The obstacle.
            element: The intersection.
            waiting: For how many seconds both have been standing.
        """
        s = self._settings
        # Seen from the centre of the intersection, which is between both lanes
        half = element.length / 2
        x = obj.x - (element.start - self._driven) - half
        y = obj.y - s.lane_width / 2
        if max(abs(x), abs(y)) < half:
            return True  # in the middle of the intersection

        velocity_x = obj.velocity_x + self._own_speed()
        if math.hypot(velocity_x, obj.velocity_y) > s.moving_speed:
            comes_closer = x * velocity_x + y * obj.velocity_y < 0
            matters = comes_closer and math.hypot(x, y) < s.priority_distance_moving
        else:
            # Without a sign it is priority to the right: from the left they wait for us
            waits_for_us = waiting >= s.priority_patience or (
                element.sign is None and y > half
            )
            matters = math.hypot(x, y) < s.priority_distance and not waits_for_us
        if abs(x) > abs(y):
            # On our own road. Oncoming traffic only matters if we turn left, and what
            # drives ahead of us never does
            matters = matters and x > 0 and y > 0 and element.direction == "left"
        return matters

    def _update_pedestrians(
        self,
        sensors: Sensors,
        objects: list[TrackedObject],
        time: float,
        *,
        can_see: bool,
    ) -> None:
        """Watch the crosswalk and its waiting areas."""
        s = self._settings
        element = self._element
        if element is None or element.name != "crosswalk":
            sensors.pedestrian_detected = sensors.pedestrian_cleared = False
            return
        watch = self._pedestrians
        if not can_see:
            # Somebody could be on the road without us knowing
            watch.road_used_at = time
        # The waiting areas are about as long as the crosswalk. The tolerance is added
        # on both sides, because the measured positions are not exact either
        start = element.start - self._driven - s.sign_tolerance
        end = start + s.crosswalk_length + 3 * s.sign_tolerance
        seen: dict[int, Side] = {
            obj.tracked_id: self._side_of(obj, sensors)
            for obj in objects
            if obj.class_id == OBJECTS.PEDESTRIAN.value and start < obj.x < end
        }
        if can_see:
            watch.update(seen, time)

        sensors.pedestrian_detected = bool(watch.last)
        empty_for = time - watch.road_used_at
        sensors.pedestrian_cleared = (
            watch.have_crossed() and empty_for >= s.pedestrian_clear_time
        ) or min(empty_for, sensors.standstill_time) >= s.pedestrian_patience

    def _side_of(self, obj: TrackedObject, sensors: Sensors) -> Side:
        """Return on which side of the road an object is, or whether it is on it."""
        if self._lane_of(obj, sensors) is not None or sensors.right_path is None:
            return "road"
        middle_of_right_lane = float(np.polyval(sensors.right_path, obj.x / 1000))
        return "right" if obj.y < middle_of_right_lane * 1000 else "left"

    # ---------------------------------------------------------------------------
    # Obstacles
    # ---------------------------------------------------------------------------

    def _update_obstacles(
        self,
        sensors: Sensors,
        objects: list[TrackedObject],
        active: set[str],
        time: float,
    ) -> None:
        """Look for obstacles in both lanes."""
        if "ARMED" in active:
            self._obstacle = None
            self._left_blocked_at = None
        if self._parking:
            # Smarty is turned, so parked cars may seem to be in our lane. And after
            # that everything has to be checked again
            self._obstacle = None
            self._left_blocked_at = time
            objects = []
        vehicles = [obj for obj in objects if obj.class_id == OBJECTS.VEHICLE.value]
        self._motion.update(vehicles, self._own_speed(), time)
        lanes = [(obj, self._lane_of(obj, sensors)) for obj in vehicles]
        self._follow_obstacle(
            [obj for obj, lane in lanes if lane == "right"], active, time
        )
        in_left_lane = [obj for obj, lane in lanes if lane == "left"]
        if any(self._blocks_left_lane(obj, time) for obj in in_left_lane):
            self._left_blocked_at = time
        # While we change lanes for about 2 s, the others come closer. Not more than
        # 300 mm though, because they have to stop 500 mm in front of a barred area. If
        # we returned even earlier, we would drive into it
        own = self._own_speed()
        self._left_free = min(
            (
                obj.x - min(max(0.0, -obj.velocity_x - own) * 2, 300)
                for obj in in_left_lane
                if obj.x > 0
            ),
            default=math.inf,
        )

    def _lane_of(self, obj: TrackedObject, sensors: Sensors) -> Lane | None:
        """Return the lane an object is in, None if it is beside the track."""
        if sensors.right_path is None or sensors.left_path is None:
            return None
        x = obj.x / 1000  # mm -> m
        right = abs(obj.y - float(np.polyval(sensors.right_path, x)) * 1000)
        left = abs(obj.y - float(np.polyval(sensors.left_path, x)) * 1000)
        # Both touch each other at this distance between the centres
        s = self._settings
        reach = (s.lane_width + obj.width) / 2 - s.lane_overlap
        if min(right, left) > reach:
            return None
        # An object on the centre line counts for the lane that it covers more
        return "right" if right <= left else "left"

    def _blocks_left_lane(self, obj: TrackedObject, time: float) -> bool:
        """Check whether an object in the left lane prevents overtaking."""
        limit = self._settings.left_lane_distance
        if self._obstacle is not None and self._motion.is_standing(obj, time):
            # It will not come closer, so we are back in the right lane before it
            ahead = self._obstacle.position - self._driven
            limit = min(limit, ahead + self._settings.obstacle_spacing)
        return obj.x < limit

    def _follow_obstacle(
        self, in_right_lane: list[TrackedObject], active: set[str], time: float
    ) -> None:
        """Update the remembered obstacle, or look for a new one."""
        s = self._settings
        if self._obstacle is not None:
            visible = self._find_again(self._obstacle, in_right_lane)
            self._move_obstacle(self._obstacle, visible, time)
            ahead = self._obstacle.position - self._driven
            passed = ahead < -s.pass_distance
            # Trust the camera, except where it cannot see the obstacle
            vanished = (
                visible is None
                and ahead > s.blind_distance
                and not active & OBSTACLE_OUT_OF_SIGHT
            )
            if passed or vanished or ahead > s.lost_distance:
                self._obstacle = None

        passing = active & RETURN_EVENTS.keys()
        reach = s.lost_distance if passing else s.obstacle_distance
        ahead = [obj for obj in in_right_lane if 0 < obj.x < reach]
        if self._obstacle is None and ahead and "ARMED" not in active:
            nearest = min(ahead, key=lambda obj: obj.x)
            self._obstacle = Obstacle(nearest.tracked_id, 0.0, 0.0, dynamic=False)
            self._move_obstacle(self._obstacle, nearest, time)

    def _find_again(
        self, obstacle: Obstacle, objects: list[TrackedObject]
    ) -> TrackedObject | None:
        """Return the object that is the remembered obstacle, None if not visible."""
        for obj in objects:
            if obj.tracked_id == obstacle.tracked_id:
                return obj
        # The tracking gives a new ID if it has lost the object for a moment. There is
        # never a second obstacle within the spacing, so the place is enough
        expected = obstacle.position - self._driven
        near = [
            obj
            for obj in objects
            if abs(obj.x - expected) < self._settings.obstacle_spacing / 2
        ]
        return min(near, key=lambda obj: abs(obj.x - expected), default=None)

    def _move_obstacle(
        self, obstacle: Obstacle, visible: TrackedObject | None, time: float
    ) -> None:
        """Update where the obstacle is, estimate it if it is not visible."""
        if visible is None:
            obstacle.position += obstacle.speed * self._tick_length
            return
        obstacle.tracked_id = visible.tracked_id
        obstacle.position = self._driven + visible.x
        # Once dynamic, always dynamic, it may only have stopped for a moment. And
        # according to the rules there are no static obstacles in a no-passing zone
        if self._motion.is_moving(visible, time) or self._no_passing.active:
            obstacle.dynamic = True
        if obstacle.dynamic:
            obstacle.speed = max(0.0, visible.velocity_x + self._own_speed())


def _distance_to(line: CrossingLine) -> float:
    """Return how far ahead a line is in mm, measured at the middle of Smarty."""
    if line.y1 == line.y2:
        return min(line.x1, line.x2)
    # Where the line crosses y = 0, or its closer end if it does not reach that far
    share = max(0.0, min(1.0, line.y1 / (line.y1 - line.y2)))
    return line.x1 + share * (line.x2 - line.x1)


def _is_ahead(obj: TrackedObject, distance: float) -> bool:
    """Check whether an object is ahead of Smarty and not too far away.

    Only the way forward counts. In the left lane a sign is far away on the right side,
    but we still reach it just as soon.
    """
    return 0 < obj.x < distance


def _usable(path: tuple[float, ...] | None) -> tuple[float, ...] | None:
    """Return the path, or None if it is empty or contains NaN or infinity."""
    if path and all(math.isfinite(value) for value in path):
        return path
    return None
