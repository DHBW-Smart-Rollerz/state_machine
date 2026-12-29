"""Tests of the lanes and the zones, without ROS."""

import math
from dataclasses import replace
from pathlib import Path

import pytest
from sismic.io import import_from_yaml
from smarty_utils.enums import OBJECTS, SIGNS

from state_machine.input.environment import Environment, EnvironmentSettings
from state_machine.input.raw_data import CrossingLine, RawData, TrackedObject
from state_machine.logic.sensors import Sensors

CHART = import_from_yaml(
    filepath=str(Path(__file__).parents[1] / "config" / "smarty.yaml")
)


class Bench:
    """Environment with raw data that is set by hand."""

    def __init__(self, **settings):
        self.raw = RawData()
        self.sensors = Sensors()
        self.environment = Environment(self.raw, EnvironmentSettings(**settings))
        self.time = 0.0

    def see(self, right, left):
        """Store a new pair of paths, like the subscribers do."""
        self.raw.right_path = right
        self.raw.left_path = left
        self.raw.path_count += 1

    def tick(self, *states, wait=0.02):
        self.time += wait
        events = self.environment.tick(
            self.sensors, set(states or ["LANE_FOLLOW", "NO_LIMIT"]), self.time
        )
        # The statechart ignores unknown events without a message
        assert {name for name, _ in events} <= set(CHART.events_for())
        return [name for name, _ in events]

    def signs(self, **distances):
        """Show signs, given by name and distance ahead. They stand on the right."""
        self.raw.tracked_objects = [
            TrackedObject(i, SIGNS[name].value, x, -250.0, 0.0, 0.0, 0.9, 100.0)
            for i, (name, x) in enumerate(distances.items())
        ]

    def drive(self, distance, *states):
        """Drive a distance in mm at 0.5 m/s and return all events."""
        self.raw.velocity = 0.5
        return [e for _ in range(round(distance / 10)) for e in self.tick(*states)]


@pytest.fixture
def bench() -> Bench:
    return Bench()


@pytest.mark.parametrize(
    ("right_y", "lane"),
    [
        # y of the right lane in metres, the left lane is 0.4 m further to the left
        (0.0, "right"),
        (0.09, "right"),
        (-0.09, "right"),
        (-0.11, None),
        (-0.2, None),  # exactly on the centre line
        (-0.29, None),
        (-0.31, "left"),
        (-0.4, "left"),
        (0.3, None),  # right of the road
        (-0.7, None),  # left of the road
    ],
)
def test_lane_counts_only_if_smarty_is_completely_in_it(bench, right_y, lane):
    # A curve ahead must not matter, only the place where Smarty is
    bench.see((0.5, -0.8, 0.0, right_y), (0.5, -0.8, 0.0, right_y + 0.4))
    bench.tick()
    assert bench.sensors.lane == lane


def test_passes_on_the_paths(bench):
    bench.see((0.1, 0.0), (0.1, 0.4))
    bench.tick()
    assert bench.sensors.right_path == (0.1, 0.0)
    assert bench.sensors.left_path == (0.1, 0.4)


def test_knows_no_lane_before_the_first_path(bench):
    bench.tick()
    assert bench.sensors.right_path is None
    assert bench.sensors.lane is None


def test_forgets_old_paths_and_goes_on_with_new_ones(bench):
    bench.see((0.0,), (0.4,))
    bench.tick()
    bench.tick(wait=0.48)
    assert bench.sensors.lane == "right"
    bench.tick(wait=0.04)
    assert bench.sensors.right_path is None
    assert bench.sensors.left_path is None
    assert bench.sensors.lane is None
    # The same values again, but in a new message
    bench.see((0.0,), (0.4,))
    bench.tick()
    assert bench.sensors.lane == "right"


@pytest.mark.parametrize("path", [(), (0.0, math.nan), (math.inf, 0.0)])
def test_ignores_unusable_paths(bench, path):
    bench.see(path, (0.4,))
    bench.tick()
    assert bench.sensors.right_path is None
    assert bench.sensors.left_path == (0.4,)


def test_contradicting_paths_are_no_lane(bench):
    bench.see((0.0,), (0.05,))
    bench.tick()
    assert bench.sensors.lane is None


def test_far_signs_are_ignored(bench):
    bench.signs(SPEED_LIMIT_30=600.0, FAST_TRACK=900.0, NO_OVERTAKING=900.0)
    assert bench.tick() == []
    assert not bench.sensors.no_passing
    assert not bench.sensors.on_expressway


def test_sees_signs_from_the_left_lane(bench):
    bench.signs(SPEED_LIMIT_30=400.0)
    bench.raw.tracked_objects = [
        replace(obj, y=-700.0) for obj in bench.raw.tracked_objects
    ]
    assert bench.tick("SO_PASS", "NO_LIMIT") == [
        "speed_limit_detected",
        "obstacle_passed",
    ]


def test_speed_limit(bench):
    bench.signs(SPEED_LIMIT_30=400.0)
    assert bench.tick() == ["speed_limit_detected"]
    # Still visible, but the statechart already knows it
    assert bench.tick("LANE_FOLLOW", "LIMIT_ACTIVE") == []
    bench.signs()
    assert bench.drive(2000, "LIMIT_ACTIVE") == []
    bench.signs(SPEED_LIMIT_30_LIFTED=300.0)
    assert bench.tick("LIMIT_ACTIVE") == []
    bench.signs()
    assert bench.drive(280, "LIMIT_ACTIVE") == []
    assert "speed_limit_ended" in bench.drive(40, "LIMIT_ACTIVE")


def test_no_passing_ends_only_when_the_sign_is_reached(bench):
    bench.signs(NO_OVERTAKING=700.0)
    bench.tick()
    assert bench.sensors.no_passing
    bench.signs()
    bench.drive(1000)
    # The first estimate of the distance is wrong and gets corrected
    bench.signs(NO_OVERTAKING_LIFTED=200.0)
    bench.tick()
    bench.signs(NO_OVERTAKING_LIFTED=500.0)
    bench.tick()
    bench.signs()
    bench.drive(480)
    assert bench.sensors.no_passing
    bench.drive(40)
    assert not bench.sensors.no_passing


def test_zone_does_not_end_while_standing_still(bench):
    bench.signs(NO_OVERTAKING=700.0)
    bench.tick()
    bench.signs(NO_OVERTAKING_LIFTED=300.0)
    bench.raw.velocity = 0.0
    bench.tick()
    bench.signs()
    for _ in range(500):
        bench.tick()
    assert bench.sensors.no_passing


def test_next_zone_may_begin_where_the_last_one_ends(bench):
    bench.signs(NO_OVERTAKING=700.0)
    bench.tick()
    bench.signs(NO_OVERTAKING_LIFTED=20.0, NO_OVERTAKING=20.0)
    bench.tick()
    # The tracking still reports both signs for a while after they were passed
    bench.signs(NO_OVERTAKING_LIFTED=-10.0, NO_OVERTAKING=-10.0)
    bench.drive(100)
    bench.signs()
    bench.drive(1000)
    assert bench.sensors.no_passing


def test_expressway_waits_until_the_statechart_can_react(bench):
    bench.signs(FAST_TRACK=700.0)
    assert bench.tick("SO_LEFT") == []
    bench.signs()
    assert bench.sensors.on_expressway
    assert bench.tick("LANE_FOLLOW") == ["expressway_detected"]
    assert bench.drive(5000, "EXPRESSWAY") == []
    bench.signs(FAST_TRACK_LIFTED=100.0)
    bench.tick("EXPRESSWAY")
    bench.signs()
    assert "expressway_ended" in bench.drive(120, "EXPRESSWAY")
    assert not bench.sensors.on_expressway


def test_forgets_the_zones_before_a_new_attempt(bench):
    bench.signs(SPEED_LIMIT_30=300.0, FAST_TRACK=300.0, NO_OVERTAKING=300.0)
    bench.tick("STOPPED")
    bench.signs()
    bench.tick("ARMED")
    assert not bench.sensors.no_passing
    assert not bench.sensors.on_expressway
    assert bench.tick() == []


@pytest.mark.parametrize("sign", ["STOP", "GIVE_WAY", "CROSSWALK", "PARKING"])
def test_expressway_ends_if_its_end_sign_was_missed(bench, sign):
    bench.signs(FAST_TRACK=700.0)
    bench.tick()
    bench.signs(**{sign: 700.0})
    assert bench.tick("EXPRESSWAY") == ["expressway_ended"]


def test_other_signs_do_not_end_the_no_passing_zone(bench):
    bench.signs(NO_OVERTAKING=700.0)
    bench.tick()
    bench.signs(STOP=300.0)
    bench.tick()
    assert bench.sensors.no_passing


def show(bench, *objects):
    """Show objects, given as (type, x, y). Smarty is in the middle of the right lane."""
    bench.see((0.0,), (0.4,))
    bench.raw.tracking_count += 1
    bench.raw.tracked_objects = [
        TrackedObject(i, kind.value, x, y, 0.0, 0.0, 0.9, 100.0)
        for i, (kind, x, y) in enumerate(objects)
    ]


def test_does_not_trust_the_tracking_when_the_sign_has_left_the_image(bench):
    show(bench, (SIGNS.CROSSWALK, 500.0, -300.0))
    bench.tick()
    distance = bench.sensors.distance
    assert distance == pytest.approx(500 + 300 - 260)
    # Smarty stands, but the tracking still assumes the old speed and moves the sign
    show(bench, (SIGNS.CROSSWALK, 100.0, -300.0))
    bench.tick()
    assert bench.sensors.distance == distance


def test_crosswalk_is_clear_only_after_both_pedestrians_have_crossed(bench):
    sign = (SIGNS.CROSSWALK, 500.0, -300.0)
    show(
        bench,
        sign,
        (OBJECTS.PEDESTRIAN, 900.0, -400.0),
        (OBJECTS.PEDESTRIAN, 900.0, 800.0),
    )
    bench.tick()
    assert bench.sensors.pedestrian_detected
    show(
        bench,
        sign,
        (OBJECTS.PEDESTRIAN, 900.0, 800.0),
        (OBJECTS.PEDESTRIAN, 900.0, 850.0),
    )
    bench.tick()
    assert not bench.sensors.pedestrian_cleared
    show(
        bench,
        sign,
        (OBJECTS.PEDESTRIAN, 900.0, 800.0),
        (OBJECTS.PEDESTRIAN, 900.0, -400.0),
    )
    bench.tick()
    assert bench.sensors.pedestrian_cleared


def test_does_not_return_into_the_obstacle_beside_us(bench):
    show(bench, (OBJECTS.VEHICLE, 100.0, 0.0), (OBJECTS.VEHICLE, 600.0, 400.0))
    assert bench.tick("SO_PASS") == []


def test_checks_the_crosswalk_again_after_remote_control(bench):
    show(bench, (SIGNS.CROSSWALK, 500.0, -300.0))
    assert bench.tick() == ["crosswalk_detected"]
    bench.tick("CROSSWALK")
    bench.tick("RC_MODE")
    # The way back may lead through RETURN_RIGHT first instead of CROSSWALK
    bench.tick("RETURN_RIGHT")
    assert bench.tick() == ["crosswalk_detected"]


def test_line_at_the_exit_of_the_start_box_means_nothing(bench):
    show(bench)
    bench.raw.crossing_lines = [CrossingLine(0, 500.0, 200.0, 500.0, -200.0, 1.0)]
    bench.raw.crossing_count = 1
    assert bench.tick("START_BOX", "LEAVING_BOX") == []
    assert bench.sensors.element is None


def test_measures_the_distance_to_a_slanted_line_at_the_middle(bench):
    show(bench)
    bench.raw.crossing_lines = [
        CrossingLine(4, 400.0, -400.0, 900.0, -400.0, 1.0),  # of the road on the right
        CrossingLine(1, 700.0, 300.0, 600.0, -100.0, 1.0),
    ]
    bench.raw.crossing_count = 1
    assert bench.tick() == ["intersection_detected"]
    assert bench.sensors.distance == pytest.approx(625 - 260)


@pytest.mark.parametrize(("confidence", "x"), [(0.4, 500.0), (1.0, 900.0)])
def test_ignores_uncertain_and_far_lines(bench, confidence, x):
    show(bench)
    bench.raw.crossing_lines = [CrossingLine(0, x, 200.0, x, -200.0, confidence)]
    bench.raw.crossing_count = 1
    assert bench.tick() == []


def test_waits_at_the_intersection_if_the_tracking_is_dead(bench):
    show(bench, (SIGNS.STOP, 500.0, -300.0))
    bench.tick()
    assert not bench.sensors.obstacle_has_priority
    bench.tick("X_STOP", wait=1.0)
    assert bench.sensors.obstacle_has_priority


def start_line(bench, distance):
    """Send one message that the start line is this far ahead."""
    bench.raw.start_line_distance = distance
    bench.raw.start_line_count += 1


def test_start_line_counts_when_the_whole_car_has_crossed_it(bench):
    start_line(bench, 500.0)
    # It leaves the image long before that. The rear edge is 100 mm behind the origin
    assert bench.drive(580, "IN_MISSION") == []
    assert bench.drive(40, "IN_MISSION") == ["start_line_crossed"]
    assert bench.drive(4000, "IN_MISSION") == []


def test_start_line_right_behind_the_box_is_not_lost(bench):
    start_line(bench, 300.0)
    # Crossed while the statechart does not count the laps yet
    assert bench.drive(1000, "START_BOX", "LEAVING_BOX") == []
    assert bench.tick("IN_MISSION") == ["start_line_crossed"]
    assert bench.tick("IN_MISSION") == []


def test_start_line_is_never_counted_twice(bench):
    start_line(bench, 200.0)
    assert bench.drive(400, "IN_MISSION") == ["start_line_crossed"]
    # A wrong detection shortly after the crossing
    start_line(bench, 100.0)
    assert bench.drive(5000, "IN_MISSION") == []
    start_line(bench, 200.0)
    assert bench.drive(400, "IN_MISSION") == ["start_line_crossed"]


def test_corrects_the_position_of_the_start_line(bench):
    start_line(bench, 900.0)
    bench.tick("IN_MISSION")
    start_line(bench, 500.0)
    assert bench.drive(620, "IN_MISSION") == ["start_line_crossed"]


@pytest.mark.parametrize("distance", [1100.0, 0.0, -50.0, math.nan, math.inf])
def test_ignores_impossible_and_far_start_lines(bench, distance):
    start_line(bench, distance)
    assert bench.drive(2000, "IN_MISSION") == []


def test_forgets_the_start_line_before_a_new_attempt(bench):
    start_line(bench, 300.0)
    bench.tick("STOPPED")
    start_line(bench, 300.0)
    bench.tick("START_BOX", "ARMED")
    assert bench.drive(2000, "IN_MISSION") == []


LANE_PARK_OPEN = ("LANE_FOLLOW", "PARK_OPEN")


@pytest.fixture
def parking() -> Bench:
    """Return a bench in front of a parking zone."""
    bench = Bench(parking_enabled=True)
    show(bench, (SIGNS.PARKING, 700.0, -300.0))
    return bench


def test_parking_zone_is_an_ordinary_road_while_parking_is_disabled(bench):
    show(bench, (SIGNS.PARKING, 700.0, -300.0))
    assert bench.tick(*LANE_PARK_OPEN) == []
    assert bench.sensors.element is None


def test_reports_the_parking_zone_only_if_smarty_has_not_parked_yet(parking):
    assert parking.tick("LANE_FOLLOW", "PARK_DONE") == []
    show(parking)
    # The sign has left the image, but the start line opens the parking again
    assert parking.tick(*LANE_PARK_OPEN) == ["parking_zone_detected"]
    assert parking.sensors.element == "parking_zone"
    assert not parking.sensors.at_element


def test_is_at_the_parking_zone_only_in_a_spot(parking):
    parking.tick(*LANE_PARK_OPEN)
    parking.drive(2000, "PK_SEARCH", "PARK_OPEN")
    assert not parking.sensors.at_element  # in the zone, but still on the road
    for state in ("PK_ENTER", "PK_PARKED", "RC_MODE"):
        parking.see((0.32,), (0.72,))  # beside the road
        parking.tick(state, "PARK_DONE")
        assert parking.sensors.element == "parking_zone"
        assert parking.sensors.at_element
    # The remote control has driven back to the road, there is nothing to leave
    parking.see((0.0,), (0.4,))
    parking.tick("RC_MODE", "PARK_DONE")
    assert not parking.sensors.at_element


def test_sees_no_elements_while_parking(parking):
    for _ in range(160):
        show(parking, (SIGNS.PARKING, 700.0, -300.0))
        parking.tick(*LANE_PARK_OPEN)
    assert parking.sensors.left_lane_clear
    # Turned to the left. Now a parked car is ahead, so close that it would still be
    # remembered when it is not visible any more. And we see the signs of another road
    show(
        parking,
        (OBJECTS.VEHICLE, 300.0, 0.0),
        (SIGNS.STOP, 450.0, -300.0),
        (SIGNS.NO_OVERTAKING, 450.0, -300.0),
    )
    parking.tick("PK_ENTER", "PARK_DONE")
    parking.tick("PK_EXIT", "PARK_DONE")
    assert parking.sensors.element == "parking_zone"
    assert not parking.sensors.no_passing
    show(parking)
    assert parking.tick("LANE_FOLLOW", "PARK_DONE") == []
    assert parking.sensors.element is None
    assert not parking.sensors.left_lane_clear  # has to be checked again


def test_search_ends_when_the_next_element_follows(parking):
    parking.tick(*LANE_PARK_OPEN)
    show(parking)
    assert parking.drive(3000, "PK_SEARCH", "PARK_OPEN") == []
    show(parking, (SIGNS.STOP, 550.0, -300.0))
    parking.tick("PK_SEARCH", "PARK_OPEN")
    assert parking.tick("PK_SEARCH", "PARK_OPEN") == ["parking_zone_exited"]
    assert parking.tick(*LANE_PARK_OPEN) == ["intersection_detected"]


def test_forgets_the_parking_zone_of_the_last_lap(parking):
    parking.tick("LANE_FOLLOW", "PARK_DONE")
    show(parking)
    parking.drive(6000, "LANE_FOLLOW", "PARK_DONE")
    start_line(parking, 100.0)
    parking.drive(300, "IN_MISSION", "LANE_FOLLOW", "PARK_DONE")
    assert parking.tick(*LANE_PARK_OPEN) == []


def test_parking_zone_right_behind_the_start_line_is_not_forgotten(parking):
    # The sign is already visible before Smarty crosses the line
    start_line(parking, 100.0)
    parking.tick("LANE_FOLLOW", "PARK_DONE")
    show(parking)
    events = parking.drive(300, "IN_MISSION", "LANE_FOLLOW", "PARK_DONE")
    assert events == ["start_line_crossed"]
    assert parking.tick(*LANE_PARK_OPEN) == ["parking_zone_detected"]


def test_knows_that_it_is_in_a_spot_even_if_the_zone_has_just_ended(parking):
    show(parking)
    parking.see((0.32,), (0.72,))
    parking.tick("PK_ENTER", "PARK_DONE")
    parking.tick("RC_MODE", "PARK_DONE")
    assert parking.sensors.element == "parking_zone"
    assert parking.sensors.at_element
