"""Step 2: what is on the track. So far lanes, zones and obstacles."""

import math
from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np
from smarty_utils.enums import OBJECTS, SIGNS

from state_machine.input.raw_data import Event, RawData, TrackedObject
from state_machine.logic.sensors import Lane, Sensors

# None of these elements exists on an expressway. If we see one of their signs, we must
# have missed the sign at the end of the expressway
NOT_ON_EXPRESSWAY = (
    SIGNS.STOP,
    SIGNS.GIVE_WAY,
    SIGNS.CROSSWALK,
    SIGNS.PRIORITY_ONCOMING_TRAFFIC,
    SIGNS.PARKING,
)
# States in which the obstacle may leave the image, although it is still there: Smarty
# pulls out, or the remote control drives anywhere
OBSTACLE_OUT_OF_SIGHT = {"STATIC_OBSTACLE", "DO_LEFT", "DO_PASS", "RC_MODE"}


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
        # Reading of the distance counter at the end sign, None if it was not seen yet
        self._ends_at: float | None = None

    def reset(self) -> None:
        """Forget everything, a new attempt starts."""
        self.active = False
        self._ends_at = None

    def update(self, objects: list[TrackedObject], driven: float) -> None:
        """Look for both signs.

        Args:
            objects: Everything the tracking sees at the moment.
            driven: Reading of the distance counter in mm.
        """
        near = {
            obj.class_id: obj
            for obj in objects
            if math.hypot(obj.x, obj.y) < self._distance
        }
        # The sign leaves the image before we reach it. So remember where it stands, and
        # correct it as long as it is visible
        if self._end in near:
            self._ends_at = driven + near[self._end].x
        reached_end = self._ends_at is not None and driven >= self._ends_at
        if reached_end or self._impossible & near.keys():
            self.active = False
            self._ends_at = None
        # Checked last, because the next zone may begin where this one ends
        if self._begin in near:
            self.active = True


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
        is_fast, since = self._objects[obj.tracked_id]
        return not is_fast and time - since >= self._duration


@dataclass(slots=True)
class Obstacle:
    """The next obstacle in the right lane, remembered until Smarty has passed it."""

    tracked_id: int
    position: float  # reading of the distance counter at its front, in mm
    speed: float  # mm/s, 0 if it is static
    dynamic: bool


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
        events = self._update_zones(sensors, active)
        events += self._update_obstacles(sensors, active, time)
        # TODO: Intersections, barred areas, crosswalks and the parking zone follow in
        # the next steps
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
            else:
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
    # Obstacles
    # ---------------------------------------------------------------------------

    def _update_obstacles(
        self, sensors: Sensors, active: set[str], time: float
    ) -> list[Event]:
        """Look for obstacles in both lanes and report the next one."""
        s = self._settings
        if "ARMED" in active:
            self._obstacle = None
            self._left_blocked_at = None
        fresh = self._tracking_watchdog.is_fresh(self._raw.tracking_count, time)
        vehicles = [
            obj
            for obj in (self._raw.tracked_objects if fresh else [])
            if obj.class_id == OBJECTS.VEHICLE.value
        ]
        self._motion.update(vehicles, self._own_speed(), time)
        lanes = [(obj, self._lane_of(obj, sensors)) for obj in vehicles]
        self._follow_obstacle(
            [obj for obj, lane in lanes if lane == "right"], active, time
        )

        # Without objects or paths we cannot know whether a lane is clear
        can_see = fresh and None not in (sensors.right_path, sensors.left_path)
        left = [obj for obj, lane in lanes if lane == "left"]
        if (
            self._left_blocked_at is None
            or not can_see
            or any(self._blocks_left_lane(obj, time) for obj in left)
        ):
            self._left_blocked_at = time
        too_fast = (
            self._obstacle is not None and self._obstacle.speed > s.overtaking_speed
        )
        sensors.left_lane_clear = (
            time - self._left_blocked_at >= s.left_lane_time and not too_fast
        )
        sensors.right_lane_clear = can_see and self._obstacle is None

        if self._obstacle is None:
            sensors.element = sensors.distance = None
            sensors.at_element = sensors.obstacle_ahead = False
            # Also reached if the obstacle has driven off. Compared with the state
            # instead of sent once, so Smarty can never get stuck in the left lane
            passing = active & {"SO_PASS", "DO_PASS"}
            return [("obstacle_passed", {})] if passing else []

        dynamic = self._obstacle.dynamic
        distance = self._obstacle.position - self._driven - s.front_offset
        sensors.element = "dynamic_obstacle" if dynamic else "static_obstacle"
        sensors.distance = max(0.0, distance)
        sensors.at_element = distance <= 0
        sensors.obstacle_ahead = dynamic and not sensors.at_element
        if "LANE_FOLLOW" in active and not sensors.at_element:
            return [(f"{sensors.element}_detected", {})]
        return []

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

        passing = active & {"SO_PASS", "DO_PASS"}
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


def _usable(path: tuple[float, ...] | None) -> tuple[float, ...] | None:
    """Return the path, or None if it is empty or contains NaN or infinity."""
    if path and all(math.isfinite(value) for value in path):
        return path
    return None
