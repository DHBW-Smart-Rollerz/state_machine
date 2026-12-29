"""Tests of remote control, buttons, start box and standstill, without ROS."""

from pathlib import Path

import pytest
from sismic.io import import_from_yaml
from smarty_utils.enums import SIGNS, DriveMode, RemoteState

from state_machine.input.controls import Controls
from state_machine.input.raw_data import RawData, TrackedObject
from state_machine.logic.sensors import Sensors

CHART = import_from_yaml(
    filepath=str(Path(__file__).parents[1] / "config" / "smarty.yaml")
)
GATE = TrackedObject(1, SIGNS.STOP.value, 400.0, 100.0, 0.0, 0.0, 0.9, 150.0)
FAR_SIGN = TrackedObject(2, SIGNS.STOP.value, 900.0, 100.0, 0.0, 0.0, 0.9, 150.0)


class Bench:
    """Controls with raw data that is set by hand."""

    def __init__(self):
        self.raw = RawData()
        self.sensors = Sensors()
        self.controls = Controls(self.raw)
        self.time = 0.0

    def tick(self, state: str = "MODE_SELECT", wait: float = 0.02) -> list[str]:
        """Run one tick and return the names of the events."""
        self.time += wait
        events = [e for e, _ in self.controls.tick(self.sensors, {state}, self.time)]
        # The statechart ignores unknown events without a message
        assert set(events) <= set(CHART.events_for())
        return events

    def run(self, seconds: float, state: str) -> list[str]:
        """Run many ticks and return all events."""
        return [e for _ in range(round(seconds / 0.02)) for e in self.tick(state)]


@pytest.fixture
def bench() -> Bench:
    return Bench()


@pytest.mark.parametrize(
    ("value", "mode"),
    [
        (None, None),
        (DriveMode.UNDEFINED.value, None),
        (DriveMode.FREE_DRIVE.value, "free_drive"),
        (DriveMode.OBSTACLE.value, "obstacle"),
        (DriveMode.NAVIGATION.value, "navigation"),
        (99, None),
    ],
)
def test_mode(bench, value, mode):
    bench.raw.drive_mode = value
    bench.tick()
    assert bench.sensors.mode == mode


def test_remote_control(bench):
    bench.tick()
    assert not bench.sensors.remote_active
    bench.raw.rc_state = RemoteState.RC.value
    bench.tick()
    assert bench.sensors.remote_active
    bench.raw.rc_state = RemoteState.AUTONOMOUS.value
    bench.tick()
    assert not bench.sensors.remote_active


@pytest.mark.parametrize(
    ("button", "event"),
    [
        ("ready_button", "ready"),
        ("mode_clear_button", "mode_clear"),
        ("stop_button", "stop_button"),
    ],
)
def test_holding_a_button_is_one_press(bench, button, event):
    setattr(bench.raw, button, True)
    assert bench.run(1.0, "MODE_SELECT") == [event]
    setattr(bench.raw, button, False)
    assert bench.tick() == []
    setattr(bench.raw, button, True)
    assert bench.tick() == [event]


def test_standstill_time_counts_only_while_standing(bench):
    bench.raw.velocity = 0.3
    bench.run(1.0, "X_STOP")
    assert bench.sensors.standstill_time == 0.0
    bench.raw.velocity = -0.01  # noise of the sensor
    bench.run(1.02, "X_STOP")
    assert bench.sensors.standstill_time == pytest.approx(1.0)
    bench.raw.velocity = 0.3
    bench.tick("X_CROSS")
    assert bench.sensors.standstill_time == 0.0


def test_does_not_claim_standstill_without_a_measurement(bench):
    bench.run(1.0, "RC_BRAKE")
    assert bench.sensors.standstill_time == 0.0


def test_gate_opens_once_the_sign_is_gone_long_enough(bench):
    bench.raw.tracked_objects = [GATE]
    assert bench.run(2.0, "ARMED") == []
    bench.raw.tracked_objects = [FAR_SIGN]  # the first one on the track does not matter
    assert bench.run(0.46, "ARMED") == []
    assert "gate_opened" in bench.run(0.1, "ARMED")


def test_short_dropout_does_not_open_the_gate(bench):
    for _ in range(5):
        bench.raw.tracked_objects = [GATE]
        assert bench.run(0.1, "ARMED") == []
        bench.raw.tracked_objects = []
        assert bench.run(0.4, "ARMED") == []


def test_never_starts_without_having_seen_the_gate(bench):
    assert bench.run(5.0, "ARMED") == []


def test_every_attempt_has_to_see_the_gate_again(bench):
    bench.raw.tracked_objects = [GATE]
    bench.run(1.0, "ARMED")
    bench.raw.tracked_objects = []
    bench.run(1.0, "STOPPED")
    assert bench.run(5.0, "ARMED") == []


def test_box_is_left_after_a_fixed_time(bench):
    assert bench.run(3.9, "LEAVING_BOX") == []
    assert "box_exited" in bench.run(0.2, "LEAVING_BOX")
    # The next attempt starts counting from the beginning
    bench.tick("STOPPED")
    assert bench.run(3.9, "LEAVING_BOX") == []
