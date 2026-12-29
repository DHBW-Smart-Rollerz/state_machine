"""Step 2: remote control, buttons, start box and standstill."""

from dataclasses import dataclass
from math import hypot

from smarty_utils.enums import SIGNS, DriveMode, RemoteState

from state_machine.input.raw_data import Event, RawData
from state_machine.logic.sensors import Mode, Sensors

# TODO: There is no value for mapping yet, DriveMode has to be extended
MODES: dict[int, Mode] = {
    DriveMode.FREE_DRIVE.value: "free_drive",
    DriveMode.OBSTACLE.value: "obstacle",
    DriveMode.NAVIGATION.value: "navigation",
}


@dataclass(frozen=True, slots=True)
class ControlsSettings:
    """Values to be tuned on the track."""

    # Slower than this counts as standing still, in m/s. The sensor is never exactly 0
    standstill_speed: float = 0.02
    # A stop sign closer than this is the closed gate of the start box, in mm
    gate_distance: float = 500.0
    # The sign has to be gone for this long before the gate counts as open, in seconds.
    # The detection may lose it for a few images, although the gate is still closed
    gate_open_time: float = 0.5
    # Time to drive out of the start box, in seconds
    box_exit_time: float = 4.0


class Controls:
    """Translates everything that people operate, and whether Smarty stands still."""

    def __init__(self, raw: RawData, settings: ControlsSettings | None = None):
        """Start without a pressed button.

        Args:
            raw: The latest messages.
            settings: Thresholds, None for the defaults.
        """
        self._raw = raw
        self._settings = settings or ControlsSettings()
        # Buttons that were pressed in the last tick, by the name of their event
        self._pressed: set[str] = set()
        # Start of the current standstill, None while driving
        self._standing_since: float | None = None
        # When the closed gate was seen last, None if not yet in this attempt
        self._gate_seen_at: float | None = None
        # When Smarty started to leave the box, None if it is not doing that
        self._leaving_since: float | None = None

    def tick(self, sensors: Sensors, active: set[str], time: float) -> list[Event]:
        """Set the fields of the statechart and collect the events of this tick.

        Args:
            sensors: The fields to set.
            active: Names of the active states.
            time: Current time in seconds.

        Returns:
            The events that happened since the last tick.
        """
        # An unknown mode becomes None, the statechart then keeps the current one
        sensors.mode = MODES.get(self._raw.drive_mode or 0)
        sensors.remote_active = self._raw.rc_state == RemoteState.RC.value
        sensors.standstill_time = self._standstill_time(time)

        events = self._button_events()
        if self._gate_has_opened(active, time):
            events.append(("gate_opened", {}))
        if self._has_left_box(active, time):
            events.append(("box_exited", {}))
        return events

    def _button_events(self) -> list[Event]:
        """Report every press once, no matter how long the button is held."""
        buttons = {
            "ready": self._raw.ready_button,
            "mode_clear": self._raw.mode_clear_button,
            "stop_button": self._raw.stop_button,
        }
        pressed = {event for event, is_pressed in buttons.items() if is_pressed}
        # Keep the order of the dictionary, a set has none
        new = [event for event in buttons if event in pressed - self._pressed]
        self._pressed = pressed
        return [(event, {}) for event in new]

    def _standstill_time(self, time: float) -> float:
        """Return how long Smarty has been standing still, 0.0 while driving."""
        velocity = self._raw.velocity
        # Without a measurement we must not claim that Smarty stands still
        if velocity is None or abs(velocity) > self._settings.standstill_speed:
            self._standing_since = None
            return 0.0
        if self._standing_since is None:
            self._standing_since = time
        return time - self._standing_since

    def _gate_has_opened(self, active: set[str], time: float) -> bool:
        """Check whether the closed gate was there and has disappeared."""
        if "ARMED" not in active:
            # Forget the gate, so that every attempt starts from the beginning
            self._gate_seen_at = None
            return False
        # TODO: The rules also show a QR code on the gate. Nobody detects it yet, so the
        # stop sign has to be enough
        if any(
            obj.class_id == SIGNS.STOP.value
            and hypot(obj.x, obj.y) < self._settings.gate_distance
            for obj in self._raw.tracked_objects
        ):
            self._gate_seen_at = time
        # Never start without having seen the gate, it could still be closed
        if self._gate_seen_at is None:
            return False
        return time - self._gate_seen_at >= self._settings.gate_open_time

    def _has_left_box(self, active: set[str], time: float) -> bool:
        """Check whether Smarty has driven long enough to be out of the box."""
        if "LEAVING_BOX" not in active:
            self._leaving_since = None
            return False
        if self._leaving_since is None:
            self._leaving_since = time
        return time - self._leaving_since >= self._settings.box_exit_time
