"""Tests of config/smarty.yaml together with our interpreter and Sensors.

They do not check every transition, but the behaviour the rest of the node relies on.
"""

import re
from dataclasses import fields
from pathlib import Path
from unittest.mock import Mock

import pytest
from sismic.clock import SimulatedClock
from sismic.io import import_from_yaml

from state_machine.logic.interpreter import HarelInterpreter
from state_machine.logic.sensors import Sensors

CHART_PATH = Path(__file__).parents[1] / "config" / "smarty.yaml"
OUTPUT_METHODS = ["drive", "indicator", "light_code", "speed_limit", "plan_route"]


class Car:
    """The statechart with sensors we set by hand and an output that only records."""

    def __init__(self, *, debug: bool = False):
        self.sensors = Sensors()
        # spec_set: calling a method that is not in the list raises an error
        self.output = Mock(spec_set=OUTPUT_METHODS)
        self.clock = SimulatedClock()
        self.sm = HarelInterpreter(
            import_from_yaml(filepath=str(CHART_PATH)),
            initial_context={
                "sensors": self.sensors,
                "output": self.output,
                "debug": debug,
            },
            clock=self.clock,
        )
        self.tick()

    def tick(self, *events: str, wait: float = 0.02, **sensors: object) -> None:
        """Do what state_machine_node.py does in one tick: set fields, send events, decide."""
        for name, value in sensors.items():
            setattr(self.sensors, name, value)
        self.clock.time += wait
        for event in events:
            self.sm.queue(event)
        self.sm.execute(max_steps=100)

    def start(self, mode: str) -> None:
        """Select a mode and drive out of the start box."""
        self.tick(mode=mode)
        self.tick("ready")
        self.tick("gate_opened")
        self.tick("box_exited")

    def is_in(self, state: str) -> bool:
        return state in self.sm.configuration

    @property
    def order(self) -> str:
        """The driving order that was given last."""
        return self.output.drive.call_args.args[0]


@pytest.fixture
def car() -> Car:
    return Car()


def test_every_sensor_field_in_the_chart_exists():
    used = set(re.findall(r"sensors\.(\w+)", CHART_PATH.read_text()))
    known = {field.name for field in fields(Sensors)}
    assert used <= known
    # These are only for the output. Any other unused field would be a mistake
    assert known - used == {"distance", "right_path", "left_path"}


def test_misspelled_sensor_field_raises():
    with pytest.raises(AttributeError):
        Sensors().left_lane_claer = True  # pyright: ignore[reportAttributeAccessIssue]


def test_ready_is_ignored_without_a_mode(car):
    car.tick("ready")
    assert car.is_in("MODE_SELECT")


def test_waits_in_the_box_until_the_gate_opens(car):
    car.tick(mode="obstacle")
    car.tick("ready")
    assert car.is_in("ARMED")
    assert car.order == "stand_still"
    car.tick("gate_opened")
    assert car.order == "straight"


@pytest.mark.parametrize(
    ("mode", "state", "order"),
    [
        ("free_drive", "FD_DRIVE", "both_lanes"),
        ("obstacle", "LANE_FOLLOW", "right_lane"),
        ("mapping", "MAPPING", "record_map"),
        ("navigation", "NAV_PLAN", "stand_still"),
    ],
)
def test_mode_decides_how_the_mission_starts(car, mode, state, order):
    car.start(mode)
    assert car.is_in(state)
    assert car.order == order


def test_remote_control_interrupts_a_manoeuvre_with_an_event_waiting(car):
    car.start("obstacle")
    car.tick("crosswalk_detected")
    # Both could fire in this tick: the event inside, the remote control outside
    car.tick("waiting_areas_checked", remote_active=True)
    assert car.is_in("RC_BRAKE")
    assert car.order == "brake_immediately"


def test_remote_control_wins_before_a_manoeuvre_even_starts(car):
    car.start("obstacle")
    car.tick("static_obstacle_detected")
    # Two guards become true in the same tick. Plain Sismic would start the lane change
    # first and only then switch to the remote control
    car.tick(left_lane_clear=True, remote_active=True)
    assert car.order == "brake_immediately"
    orders = [call.args[0] for call in car.output.drive.call_args_list]
    assert "change_lane_left" not in orders


def test_remote_control_is_unlocked_one_second_after_standstill(car):
    car.start("obstacle")
    car.tick(remote_active=True)
    car.tick(standstill_time=0.02)
    assert car.is_in("RC_HOLD")
    car.tick(wait=0.9)
    assert car.is_in("RC_HOLD")
    car.tick(wait=0.2)
    assert car.order == "remote_limited"


def test_returns_to_the_mission_after_remote_control():
    car = Car(debug=True)
    car.start("obstacle")
    car.tick(remote_active=True)
    assert car.order == "remote_unlimited"
    # Handed over beside an obstacle: finish passing it instead of starting again
    car.tick(remote_active=False, element="static_obstacle", at_element=True)
    assert car.is_in("SO_PASS")


def test_hold_time_at_the_stop_line_counts_from_standstill(car):
    car.start("obstacle")
    car.tick("intersection_detected")
    car.sm.queue("intersection_type_detected", type="stop_line")
    car.tick()
    assert car.order == "stop_at_line"
    # Braking takes long, but Smarty has only just come to a standstill
    car.tick(wait=5, standstill_time=0.5)
    assert car.is_in("X_STOP")
    car.tick(wait=2.5, standstill_time=3.0)
    assert car.order == "cross_straight"


def test_obstacle_mission_ends_after_three_laps(car):
    car.start("obstacle")
    # The first crossing is right behind the start box and starts lap 1
    for _ in range(3):
        car.tick("start_line_crossed")
    assert car.is_in("LAP_3")
    car.tick("start_line_crossed")
    assert car.is_in("STOPPED")
    assert car.order == "stand_still"


def test_mission_ends_when_the_time_is_over(car):
    car.start("free_drive")
    car.tick(wait=119)
    assert car.is_in("IN_MISSION")
    car.tick(wait=2)
    assert car.is_in("STOPPED")


@pytest.mark.parametrize(
    ("mode", "limited"), [("obstacle", True), ("free_drive", False)]
)
def test_speed_limit_is_ignored_in_free_drive(car, mode, limited):
    car.start(mode)
    car.tick("speed_limit_detected")
    car.output.speed_limit.assert_called_with(limited)


def test_parks_only_once_per_lap(car):
    car.start("obstacle")
    car.tick("parking_zone_detected")
    car.sm.queue("parking_spot_found", side="right")
    car.tick()
    assert car.order == "park"
    car.tick("parked")
    car.tick(wait=1.1, lane=None)
    assert car.order == "leave_parking_spot"
    car.tick(lane="right")
    # The sign is still visible, but Smarty has already parked in this lap
    car.tick("parking_zone_detected")
    assert car.is_in("LANE_FOLLOW")
    car.tick("start_line_crossed")
    car.tick("parking_zone_detected")
    assert car.is_in("PK_SEARCH")
