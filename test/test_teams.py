"""Tests of the messages from parking and navigation, together with the statechart."""

from pathlib import Path
from unittest.mock import Mock

import pytest
from sismic.clock import SimulatedClock
from sismic.io import import_from_yaml

from state_machine.input.raw_data import RawData
from state_machine.input.teams import Teams
from state_machine.logic.interpreter import HarelInterpreter
from state_machine.logic.sensors import Sensors

CHART_PATH = Path(__file__).parents[1] / "config" / "smarty.yaml"


class Car:
    """Teams and the real statechart, all other events are sent by hand."""

    def __init__(self, mode):
        self.raw = RawData()
        self.sensors = Sensors()
        self.sensors.mode = mode
        self.teams = Teams(self.raw)
        self.output = Mock()
        self.chart = import_from_yaml(filepath=str(CHART_PATH))
        self.clock = SimulatedClock()
        self.sm = HarelInterpreter(
            self.chart,
            initial_context={
                "sensors": self.sensors,
                "output": self.output,
                "debug": True,
            },
            clock=self.clock,
        )
        self.sm.execute()
        for event in ("ready", "gate_opened", "box_exited"):
            self.sm.queue(event).execute()

    def tick(self, *others, wait=0.02):
        """Run one tick like the node and return the names of the events of Teams."""
        self.clock.time += wait
        active = set(self.sm.configuration)
        events = self.teams.tick(self.sensors, active, self.clock.time)
        # The statechart ignores unknown events without a message
        assert {name for name, _ in events} <= set(self.chart.events_for())
        for event in others:
            self.sm.queue(event)
        for name, values in events:
            self.sm.queue(name, **values)
        self.sm.execute(max_steps=100)
        return [name for name, _ in events]

    def is_in(self, state):
        return state in self.sm.configuration

    def parking(self, state, y=None):
        """Receive messages of the parking node."""
        self.raw.parking_state = state
        self.raw.parking_state_count += 1
        if y is not None:
            self.raw.parking_target_y = y

    def answer(self, *, found):
        """Receive the answer of the navigation to the question for a route."""
        self.raw.route_found = found
        self.raw.route_count += 1

    def passes(self, landmark):
        """Receive the message that Smarty has passed a landmark."""
        self.raw.passed_landmark = landmark
        self.raw.landmark_count += 1

    def asked_for(self):
        """Return the landmarks that the navigation was asked for, in order."""
        return [call.args[0] for call in self.output.plan_route.call_args_list]


# ---------------------------------------------------------------------------
# Parking
# ---------------------------------------------------------------------------


@pytest.fixture
def parking() -> Car:
    """Return a car that is looking for a parking spot."""
    car = Car("obstacle")
    car.parking("search")
    car.tick("parking_zone_detected")
    assert car.is_in("PK_SEARCH")
    return car


@pytest.mark.parametrize(("y", "side"), [(350.0, "left"), (-320.0, "right")])
def test_parks_on_the_side_of_the_spot(parking, y, side):
    parking.parking("stopping", y)
    assert parking.tick() == []  # it may still give up
    parking.parking("executing 1/3")
    assert parking.tick() == ["parking_spot_found"]
    assert parking.is_in("PK_ENTER")
    parking.output.indicator.assert_called_with(side)
    parking.parking("executing 3/3")
    assert parking.tick() == []
    parking.parking("parked")
    assert parking.tick() == ["parked"]
    assert parking.is_in("PK_PARKED")
    parking.output.indicator.assert_called_with("hazard")


def test_parked_means_nothing_if_we_have_not_started_to_park(parking):
    # Still the state of the last lap, or the parking node has not found a spot
    parking.parking("parked", 350.0)
    assert parking.tick() == []
    assert parking.is_in("PK_SEARCH")


def test_does_not_park_without_knowing_the_side(parking):
    parking.parking("executing 1/3")
    assert parking.tick() == []


def test_ignores_the_parking_node_outside_of_the_parking_zone():
    car = Car("obstacle")
    car.parking("executing 1/3", 350.0)
    assert car.tick() == []
    assert car.is_in("LANE_FOLLOW")


def test_does_not_trust_a_parking_node_that_has_crashed(parking):
    parking.parking("stopping", 350.0)
    parking.tick()
    parking.raw.parking_state = "executing 1/3"  # but no new message
    assert parking.tick(wait=0.6) == []


# ---------------------------------------------------------------------------
# Navigation
# ---------------------------------------------------------------------------


@pytest.fixture
def navigation() -> Car:
    """Return a car that has asked for the route to landmark 0."""
    car = Car("navigation")
    assert car.is_in("NAV_PLAN")
    assert car.asked_for() == [0]
    return car


def test_drives_to_all_landmarks_and_stops(navigation):
    navigation.raw.known_landmarks = frozenset({0, 1, 2})
    for landmark in range(3):
        assert navigation.tick() == []
        navigation.answer(found=True)
        assert navigation.tick() == ["route_found"]
        assert navigation.is_in("NAV_DRIVE_TO")
        navigation.passes(landmark)
        assert "landmark_passed" in navigation.tick()
    assert navigation.sensors.last_landmark == 2
    assert navigation.asked_for() == [0, 1, 2]
    assert navigation.is_in("STOPPED")


def test_passing_another_landmark_changes_nothing(navigation):
    navigation.answer(found=True)
    navigation.tick()
    navigation.passes(5)
    navigation.tick()
    assert navigation.is_in("NAV_DRIVE_TO")
    # The message is used only once
    assert "landmark_passed" not in navigation.tick()


def test_explores_until_the_landmark_is_in_the_map(navigation):
    navigation.raw.known_landmarks = frozenset({3})
    navigation.answer(found=False)
    assert navigation.tick() == ["no_route_known"]
    navigation.tick()
    assert navigation.is_in("NAV_EXPLORE")
    navigation.raw.known_landmarks = frozenset({3, 4})
    navigation.tick()
    assert navigation.is_in("NAV_EXPLORE")
    navigation.raw.known_landmarks = frozenset({3, 4, 0})
    navigation.tick()
    assert navigation.is_in("NAV_PLAN")
    assert navigation.asked_for() == [0, 0]


def test_drives_off_even_if_there_is_no_route_to_a_known_landmark(navigation):
    navigation.raw.known_landmarks = frozenset({0})
    navigation.answer(found=False)
    for _ in range(50):
        navigation.tick()
    # Asking again and again would mean standing still until the time is over
    assert navigation.is_in("NAV_EXPLORE")
    assert navigation.asked_for() == [0]


def test_landmark_mapped_during_remote_control_is_not_lost(navigation):
    navigation.answer(found=False)
    navigation.tick()
    navigation.sensors.remote_active = True
    navigation.tick()
    navigation.raw.known_landmarks = frozenset({0})
    navigation.tick()
    assert navigation.is_in("RC_MODE")
    navigation.sensors.remote_active = False
    navigation.tick()
    navigation.tick()
    assert navigation.asked_for()[-1] == 0
    assert navigation.is_in("NAV_PLAN")


def test_old_answers_are_ignored():
    car = Car("obstacle")
    car.answer(found=True)
    assert car.tick() == []
    # Now the same in NAV_PLAN, but the answer is from before
    active = {"NAV_PLAN"}
    assert car.teams.tick(car.sensors, active, 1.0) == []


def test_indicates_when_turning(navigation):
    navigation.answer(found=True)
    navigation.tick()
    for direction in ("left", "off", "right"):
        navigation.raw.turning = direction
        navigation.tick()
        navigation.output.indicator.assert_called_with(direction)


def test_wrong_turning_direction_does_not_stop_the_node(navigation):
    navigation.answer(found=True)
    navigation.tick()
    navigation.raw.turning = "straight"
    assert navigation.tick() == []


def test_no_landmark_is_known_at_the_start(navigation):
    navigation.tick()
    assert navigation.sensors.last_landmark == 0
