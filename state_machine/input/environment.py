"""Step 2: what is on the track. So far lanes and zones, the elements follow."""

import math
from dataclasses import dataclass

import numpy as np
from smarty_utils.enums import SIGNS

from state_machine.input.raw_data import Event, RawData, TrackedObject
from state_machine.logic.sensors import Lane, Sensors


@dataclass(frozen=True, slots=True)
class EnvironmentSettings:
    """Values to be tuned on the track."""

    # Without a new path for this long the old one is not used any more, in seconds.
    # Smarty then stands still instead of driving blindly
    path_timeout: float = 0.5
    # Smarty is completely in a lane if its centre is at most this far away from the
    # centre of the lane, in mm. Half of the space beside the car: (400 - 200) / 2
    # TODO: 200 mm is an assumed width of the car, measure it
    lane_tolerance: float = 100.0
    # Signs further away than this are ignored, in mm
    speed_limit_distance: float = 500.0
    expressway_distance: float = 800.0
    no_passing_distance: float = 800.0


class Zone:
    """A part of the track between two signs, e.g. a speed limit.

    It begins as soon as the first sign is close, but only ends when Smarty has reached
    the second one. Otherwise we would already overtake in front of the end sign, where
    the centre line is still solid.
    """

    def __init__(self, begin: SIGNS, end: SIGNS, distance: float):
        """Start outside of the zone.

        Args:
            begin: Sign at the beginning.
            end: Sign at the end.
            distance: Signs further away than this are ignored, in mm.
        """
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
        if self._ends_at is not None and driven >= self._ends_at:
            self.active = False
            self._ends_at = None
        # Checked last, because the next zone may begin where this one ends
        if self._begin in near:
            self.active = True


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
        # Number of the last path message and when it was noticed
        self._path_count = 0
        self._path_time = -math.inf
        # Distance counter in mm and the time it was last updated
        self._driven = 0.0
        self._last_time: float | None = None

        s = self._settings
        self._speed_limit = Zone(
            SIGNS.SPEED_LIMIT_30, SIGNS.SPEED_LIMIT_30_LIFTED, s.speed_limit_distance
        )
        self._expressway = Zone(
            SIGNS.FAST_TRACK, SIGNS.FAST_TRACK_LIFTED, s.expressway_distance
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
        # TODO: Intersections, obstacles, barred areas, crosswalks and the parking zone
        # follow in the next steps
        return events

    def _count_distance(self, time: float) -> None:
        """Add up how far Smarty has driven."""
        if self._last_time is not None and self._raw.velocity is not None:
            # m/s * s = m -> mm
            self._driven += self._raw.velocity * (time - self._last_time) * 1000
        self._last_time = time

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
        if self._raw.path_count != self._path_count:
            self._path_count = self._raw.path_count
            self._path_time = time

        if time - self._path_time > self._settings.path_timeout:
            sensors.right_path = sensors.left_path = None
        else:
            sensors.right_path = _usable(self._raw.right_path)
            sensors.left_path = _usable(self._raw.left_path)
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


def _usable(path: tuple[float, ...] | None) -> tuple[float, ...] | None:
    """Return the path, or None if it is empty or contains NaN or infinity."""
    if path and all(math.isfinite(value) for value in path):
        return path
    return None
