"""Step 2: what the nodes of the parking and the navigation team report."""

from state_machine.input.environment import Watchdog
from state_machine.input.raw_data import Event, RawData
from state_machine.logic.sensors import Sensors

# The parking node sends its state all the time. Without a new message for this many
# seconds it has probably crashed, then we must not trust the last state any more
PARKING_TIMEOUT = 0.5
# Anything else would raise an error in output.indicator
DIRECTIONS = ("left", "right", "off")


class Teams:
    """Translates the messages of the other teams into events for the statechart.

    TODO: Nothing of this is agreed on yet. The parking topics exist, but only on an
    unmerged branch of the parking repository. The navigation topics are a proposal.
    """

    def __init__(self, raw: RawData):
        """Start without any message.

        Args:
            raw: The latest messages.
        """
        self._raw = raw
        self._parking_watchdog = Watchdog(PARKING_TIMEOUT)
        # Number of messages that were already used
        self._routes_seen = 0
        self._landmarks_seen = 0
        # Landmarks that were in the map when the navigation planned the last route
        self._known_when_planned: frozenset[int] = frozenset()

    def tick(self, sensors: Sensors, active: set[str], time: float) -> list[Event]:
        """Set the fields of the statechart and collect the events of this tick.

        Args:
            sensors: The fields to set.
            active: Names of the active states.
            time: Current time in seconds.

        Returns:
            The events that happened since the last tick.
        """
        sensors.last_landmark = max(self._raw.known_landmarks, default=0)
        return self._parking_events(active, time) + self._navigation_events(active)

    def _parking_events(self, active: set[str], time: float) -> list[Event]:
        """Report when the parking node begins and ends its manoeuvre.

        It does not report the end of the parking zone, environment.py does that.
        """
        raw = self._raw
        if not self._parking_watchdog.is_fresh(raw.parking_state_count, time):
            return []
        # The states are "search", "stopping", "executing 1/3" and "parked". While
        # stopping, the parking node may still give up and search again
        if (
            "PK_SEARCH" in active
            and raw.parking_state.startswith("executing")
            and raw.parking_target_y is not None
        ):
            side = "left" if raw.parking_target_y > 0 else "right"
            return [("parking_spot_found", {"side": side})]
        # "parked" alone is not enough: the parking node also stays in this state after
        # the last lap, or if it has not found a spot
        if "PK_ENTER" in active and raw.parking_state == "parked":
            return [("parked", {})]
        return []

    def _navigation_events(self, active: set[str]) -> list[Event]:
        """Report the answers of the navigation and what happens on the way."""
        raw = self._raw
        events: list[Event] = []

        # We ask for one route in NAV_PLAN and get one answer. So whatever arrives in
        # another state belongs to an old question
        is_new = raw.route_count != self._routes_seen
        self._routes_seen = raw.route_count
        if is_new and "NAV_PLAN" in active:
            self._known_when_planned = raw.known_landmarks
            events.append(("route_found" if raw.route_found else "no_route_known", {}))

        # Once for every message, because Smarty may pass the same landmark again
        is_new = raw.landmark_count != self._landmarks_seen
        self._landmarks_seen = raw.landmark_count
        if is_new:
            events.append(("landmark_passed", {"id": raw.passed_landmark}))

        if "NAV_EXPLORE" in active:
            # Only the new ones. If the target was already in the map and there still is
            # no route, asking again is pointless: Smarty would never drive off
            new = raw.known_landmarks - self._known_when_planned
            events += [("landmark_mapped", {"id": i}) for i in sorted(new)]
        if "NAV_DRIVE_TO" in active and raw.turning in DIRECTIONS:
            events.append(("turning", {"direction": raw.turning}))
        return events
