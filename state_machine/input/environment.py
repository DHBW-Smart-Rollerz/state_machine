"""Step 2: what is on the track. So far only the lanes, the elements follow."""

import math
from dataclasses import dataclass

import numpy as np

from state_machine.input.raw_data import Event, RawData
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

    def tick(
        self,
        sensors: Sensors,
        active: set[str],  # noqa: ARG002 - needed as soon as the elements are added
        time: float,
    ) -> list[Event]:
        """Set the fields of the statechart and collect the events of this tick.

        Args:
            sensors: The fields to set.
            active: Names of the active states.
            time: Current time in seconds.

        Returns:
            The events that happened since the last tick.
        """
        self._update_lanes(sensors, time)
        # TODO: Signs, lines, obstacles and pedestrians follow in the next steps
        return []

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
