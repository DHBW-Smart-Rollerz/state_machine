"""Drives along a small simulated track, without ROS.

The real statechart, environment and output work together here. Only the track, the
camera and the car are simulated.
"""

from dataclasses import dataclass, replace
from pathlib import Path
from unittest.mock import Mock

import pytest
from sismic.clock import SimulatedClock
from sismic.io import import_from_yaml
from smarty_utils.enums import OBJECTS, SIGNS, CrossingLineType

from state_machine.input.environment import Environment, EnvironmentSettings
from state_machine.input.raw_data import CrossingLine, RawData, TrackedObject
from state_machine.logic.interpreter import HarelInterpreter
from state_machine.logic.sensors import Mode, Sensors
from state_machine.output.driving_orders import DrivingOrder, DrivingSettings
from state_machine.output.output import PUBLISHERS, Output

CHART_PATH = Path(__file__).parents[1] / "config" / "smarty.yaml"
TICK = 0.02
LANES = {"right": 0.0, "left": 400.0}  # lateral position of the lane centres in mm
FRONT, REAR, HALF_WIDTH = 260.0, 100.0, 100.0  # assumed size of the car around x = 0


@dataclass
class Box:
    """An obstacle on the track. Oncoming ones have a negative speed."""

    position: float  # mm along the track, edge that is closer to the start
    lane: str = "right"
    speed: float = 0.0  # mm/s
    length: float = 300.0
    width: float = 200.0
    # Only for traffic on the crossing road, instead of the lane
    crossing_y: float | None = None
    crossing_speed: float = 0.0  # mm/s, positive to the left

    @property
    def y(self) -> float:
        return LANES[self.lane] if self.crossing_y is None else self.crossing_y


@dataclass
class Pedestrian:
    """Walks over the crosswalk as soon as the car has been standing for 1 s."""

    position: float  # mm along the track
    y: float  # -400 is the waiting area on the right, 800 the one on the left
    speed: float = 300.0  # mm/s
    goal: float | None = None  # None to stay in the waiting area


class Simulation:
    """A straight track with obstacles. The car follows every command at once."""

    def __init__(
        self,
        *boxes: Box,
        settings: DrivingSettings | None = None,
        mode: Mode = "obstacle",
        environment: EnvironmentSettings | None = None,
    ):
        self.boxes = list(boxes)
        self.signs: dict[SIGNS, float] = {}
        self.barred: tuple[float, float] | None = None  # start and end, right lane
        self.pedestrians: list[Pedestrian] = []
        self.standing_since: float | None = None
        self.line: tuple[CrossingLineType, float] | None = None  # type and position
        self.start_lines: list[float] = []  # positions, one for every crossing
        self.x = self.y = self.time = self.velocity = 0.0
        self.raw = RawData()
        self.sensors = Sensors()
        self.sensors.mode = mode
        self.publishers = {key: Mock() for key in PUBLISHERS}
        self.output = Output(self.publishers, self.sensors, settings)
        self.environment = Environment(self.raw, environment)
        self.clock = SimulatedClock()
        self.chart = HarelInterpreter(
            import_from_yaml(filepath=str(CHART_PATH)),
            initial_context={
                "sensors": self.sensors,
                "output": self.output,
                "debug": False,
            },
            clock=self.clock,
        )
        self.states: list[str] = []  # every state that was entered, in order
        self.events: list[str] = []
        self.chart.execute()
        for event in ("ready", "gate_opened", "box_exited"):
            self.chart.queue(event).execute()
        assert "IN_MISSION" in self.chart.configuration

    def sent(self, key: str):
        return self.publishers[key].publish.call_args.args[0].data

    def sees(self, x: float, y: float) -> bool:
        """The camera looks forward and sees nothing close to or beside the car."""
        return 350 < x < 2500 and abs(y) < x

    def look(self) -> list[TrackedObject]:
        own = self.velocity * 1000
        things = [
            (OBJECTS.VEHICLE.value, box.position, box.y, box.speed, box.width)
            for box in self.boxes
        ]
        sideways = [box.crossing_speed for box in self.boxes]
        things += [
            (sign.value, x, -300.0, 0.0, 100.0) for sign, x in self.signs.items()
        ]
        things += [
            (OBJECTS.PEDESTRIAN.value, p.position, p.y, 0.0, 100.0)
            for p in self.pedestrians
        ]
        return [
            TrackedObject(
                i,
                cls,
                x - self.x,
                y - self.y,
                speed - own,
                sideways[i] if i < len(sideways) else 0.0,
                0.9,
                width,
            )
            for i, (cls, x, y, speed, width) in enumerate(things)
            if self.sees(x - self.x, y - self.y)
        ]

    def tick(self) -> None:
        self.time += TICK
        self.raw.velocity = self.velocity
        self.raw.tracked_objects = self.look()
        self.raw.tracking_count += 1
        self.raw.right_path = (0.0, -self.y / 1000)
        self.raw.left_path = (0.0, (400 - self.y) / 1000)
        self.raw.path_count += 1
        self.raw.crossing_lines = []
        if self.line is not None and 300 < self.line[1] - self.x < 1000:
            x = self.line[1] - self.x
            self.raw.crossing_lines = [
                CrossingLine(self.line[0].value, x, 200.0, x, -200.0, 1.0)
            ]
        self.raw.crossing_count += 1
        for position in self.start_lines:
            if 350 < position - self.x < 1200:
                self.raw.start_line_distance = position - self.x
                self.raw.start_line_count += 1

        if self.velocity:
            self.standing_since = None
        elif self.standing_since is None:
            self.standing_since = self.time
        standing = self.time - (self.standing_since or self.time)
        self.sensors.standstill_time = standing if self.standing_since else 0.0
        self.walk()

        before = set(self.chart.configuration)
        events = self.environment.tick(self.sensors, before, self.time)
        self.clock.time = self.time
        for name, values in events:
            self.events.append(name)
            self.chart.queue(name, **values)
        self.chart.execute(max_steps=100)
        self.output.publish(self.chart.configuration)
        self.states += [s for s in self.chart.configuration if s not in before]

        self.velocity = self.sent("velocity_publisher")
        self.x += self.velocity * 1000 * TICK
        # With both lanes allowed (Free Drive) it stays in the right one
        target = LANES[
            "left" if "left" in self.sent("goal_lane_publisher") else "right"
        ]
        step = self.velocity * 1000 * TICK * 0.5  # steers at most 27 degrees
        self.y += max(-step, min(step, target - self.y))
        for box in self.boxes:
            # Rules: it waits at least 500 mm before the area if we are already in it
            if (
                self.barred
                and "BA_LEFT" in self.states
                and box.speed < 0
                and self.barred[1] < box.position < self.barred[1] + 510
            ):
                box.speed = 0.0
            box.position += box.speed * TICK
            if box.crossing_y is not None:
                box.crossing_y += box.crossing_speed * TICK
            overlaps = (
                self.x - REAR < box.position + box.length
                and box.position < self.x + FRONT
                and abs(self.y - box.y) < HALF_WIDTH + box.width / 2
            )
            assert not overlaps, (
                f"crash at {self.x:.0f} mm in {self.chart.configuration}"
            )

        if self.barred is not None:
            start, end = self.barred
            beside = start < self.x + FRONT and self.x - REAR < end
            # It covers the right lane from -200 to 200 mm, but begins and ends as a
            # slope of 60 degrees
            depth = min(self.x + FRONT - start, end - self.x + REAR) * 1.73
            edge = -200 + min(depth, 400)
            assert not (beside and self.y - HALF_WIDTH < edge), (
                f"in the barred area at {self.x:.0f}"
            )

    def walk(self) -> None:
        for p in self.pedestrians:
            if p.goal is not None and self.sensors.standstill_time > 1:
                step = p.speed * TICK
                p.y += max(-step, min(step, p.goal - p.y))
            if -200 < p.y < 600 and abs(self.x + FRONT - p.position) < 200:
                assert self.velocity == 0, "drives although somebody is on the road"

    def run(self, seconds: float) -> None:
        for _ in range(round(seconds / TICK)):
            self.tick()

    def is_back(self) -> bool:
        return "LANE_FOLLOW" in self.chart.configuration and abs(self.y) < 100


def test_passes_a_static_obstacle():
    sim = Simulation(Box(3000))
    sim.run(30)
    # The left lane was already watched on the way, so there is no need to wait
    order = ["SO_LEFT", "SO_PASS", "SO_RIGHT", "LANE_FOLLOW"]
    assert [s for s in sim.states if s in order] == order
    assert sim.events.count("static_obstacle_detected") == 1
    assert sim.x > 6000


def test_is_back_in_the_right_lane_within_2_m():
    sim = Simulation(Box(3000, length=100))
    while not (sim.x > 3000 and sim.is_back()):
        sim.run(0.1)
        assert sim.time < 60
    assert sim.x - REAR < 3000 + 100 + 2000


def test_static_obstacle_in_the_left_lane_does_not_stop_smarty():
    sim = Simulation(Box(3000, lane="left"))
    sim.run(20)
    assert "OBSTACLE_EVASION" in sim.chart.configuration
    assert "STATIC_OBSTACLE" not in sim.states


def test_passes_between_static_obstacles_in_both_lanes():
    # The smallest distance that the rules allow between two obstacles
    sim = Simulation(Box(3000, length=300), Box(4300, lane="left"))
    sim.run(40)
    assert sim.is_back()
    assert sim.x > 6000


@pytest.mark.parametrize("gap", [1000, 1500, 2000])
def test_passes_two_obstacles_in_the_right_lane(gap):
    sim = Simulation(Box(3000, length=100), Box(3100 + gap))
    sim.run(45)
    assert sim.is_back()
    assert sim.x > 3100 + gap


def test_does_not_overtake_a_fast_obstacle():
    sim = Simulation(Box(1000, speed=300))
    sim.run(30)
    assert "DYNAMIC_OBSTACLE" in sim.states
    assert "DO_LEFT" not in sim.states


def test_returns_early_in_front_of_an_obstacle_in_the_left_lane():
    sim = Simulation(Box(3000, length=100), Box(4100, lane="left"))
    sim.run(40)
    assert sim.is_back()
    assert sim.x > 5000


def test_waits_for_oncoming_traffic():
    sim = Simulation(Box(3000), Box(5000, lane="left", speed=-300))
    while "SO_LEFT" not in sim.states:
        sim.tick()
        assert sim.time < 60
    assert sim.boxes[1].position < sim.x  # it has passed us
    sim.run(30)
    assert sim.is_back()


def test_overtakes_a_slow_dynamic_obstacle():
    sim = Simulation(Box(2000, speed=200))
    sim.run(60)
    assert "DO_PASS" in sim.states
    assert "SO_CHECK" not in sim.states
    assert sim.is_back()
    assert sim.x > sim.boxes[0].position


def test_follows_in_the_no_passing_zone():
    sim = Simulation(Box(2000, speed=200))
    sim.signs = {SIGNS.NO_OVERTAKING: 1500, SIGNS.NO_OVERTAKING_LIFTED: 6000}
    while sim.x < 5900:
        sim.tick()
        assert abs(sim.y) < 1  # never leaves the right lane
        assert sim.boxes[0].position - sim.x - FRONT > 295
        assert sim.time < 60
    assert "DO_FOLLOW" in sim.states
    sim.run(60)
    assert sim.x > sim.boxes[0].position


def test_does_not_pass_a_stopped_obstacle_in_the_no_passing_zone():
    # It has never moved while we saw it, but the rules say that it is a dynamic one
    sim = Simulation(Box(2000))
    sim.signs = {SIGNS.NO_OVERTAKING: 900}
    sim.run(20)
    assert "DO_FOLLOW" in sim.chart.configuration
    assert sim.y == 0


def test_remembers_the_obstacle_when_it_leaves_the_image():
    sim = Simulation(Box(3000))
    # Pulling out moves the obstacle to the edge of a narrow image
    sim.sees = lambda x, y: 350 < x < 2500 and abs(y) < 0.2 * x
    sim.run(30)
    assert sim.states.count("SO_LEFT") == 1
    assert sim.is_back()
    assert sim.x > 3000


def test_does_not_start_overtaking_if_the_no_passing_zone_begins():
    # The sign appears while Smarty already follows the obstacle
    sim = Simulation(Box(2000, speed=200), Box(4000, lane="left", speed=-100))
    while "DO_CHECK" not in sim.states:
        sim.tick()
        assert sim.time < 60
    sim.signs = {SIGNS.NO_OVERTAKING: sim.x + 700}
    sim.run(20)
    assert "DO_LEFT" not in sim.states


def test_gives_up_if_the_obstacle_is_faster():
    sim = Simulation(Box(2000, speed=200))
    while "DO_PASS" not in sim.states:
        sim.tick()
        assert sim.time < 60
    sim.boxes[0].speed = 700
    sim.run(20)
    assert sim.is_back()


def test_stands_at_a_distance_while_the_left_lane_is_blocked():
    # A static obstacle right beside the other one never lets us pass
    sim = Simulation(Box(3000), Box(3000, lane="left"))
    sim.run(20)
    assert sim.velocity == 0
    assert 3000 - sim.x - FRONT == pytest.approx(400, abs=10)


def test_does_not_trust_a_dead_tracking():
    sim = Simulation()
    sim.run(4)
    assert sim.sensors.left_lane_clear
    for _ in range(30):
        sim.time += TICK
        sim.raw.path_count += 1  # only the paths still arrive
        sim.environment.tick(sim.sensors, {"LANE_FOLLOW"}, sim.time)
    assert not sim.sensors.left_lane_clear


def test_object_beside_the_track_is_ignored():
    sim = Simulation()
    # Parked in a parallel spot, 20 mm beside the right marking
    LANES["parked"] = -320.0
    sim.boxes = [Box(3000, lane="parked")]
    sim.run(15)
    del LANES["parked"]
    assert "STATIC_OBSTACLE" not in sim.states


def test_obstacle_with_a_new_id_is_still_the_same():
    sim = Simulation(Box(3000))
    look = sim.look
    sim.look = lambda: [replace(obj, tracked_id=int(sim.time)) for obj in look()]
    sim.run(30)
    assert sim.states.count("SO_LEFT") == 1
    assert sim.is_back()


def test_forgets_the_obstacle_before_a_new_attempt():
    sim = Simulation(Box(1000))
    sim.run(0.5)
    assert sim.sensors.element == "static_obstacle"
    sim.environment.tick(sim.sensors, {"ARMED"}, sim.time)
    assert sim.sensors.element is None
    assert not sim.sensors.left_lane_clear


def test_returns_after_remote_control_beside_the_obstacle():
    sim = Simulation(Box(3000))
    while not sim.sensors.at_element:
        sim.tick()
        assert sim.time < 60
    sim.sensors.remote_active = True
    sim.run(3)
    sim.sensors.remote_active = False
    sim.tick()
    assert "SO_PASS" in sim.chart.configuration
    sim.run(20)
    assert sim.is_back()


# ---------------------------------------------------------------------------
# Barred area
# ---------------------------------------------------------------------------


def barred_area(*boxes, start=3400.0, length=2000.0, sign=300.0) -> Simulation:
    sim = Simulation(*boxes)
    sim.signs = {SIGNS.PRIORITY_ONCOMING_TRAFFIC: start - sign}
    sim.barred = (start, start + length)
    return sim


@pytest.mark.parametrize("sign", [300.0, 500.0])
@pytest.mark.parametrize("length", [1000.0, 2000.0])
def test_drives_around_a_barred_area(length, sign):
    sim = barred_area(length=length, sign=sign)
    while not (sim.x > 3400 and sim.is_back()):
        sim.run(0.1)
        assert sim.time < 60
    # Back in the right lane within 2 m
    assert sim.x - REAR < 3400 + length + 2000
    order = ["BA_LEFT", "BA_PASS", "BA_RIGHT", "LANE_FOLLOW"]
    assert [s for s in sim.states if s in order] == order


def test_waits_before_the_barred_area_for_oncoming_traffic():
    sim = barred_area(Box(5500, lane="left", speed=-300))
    while "BA_LEFT" not in sim.states:
        sim.tick()
        assert sim.time < 60
    assert sim.boxes[0].position < sim.x
    assert 3400 - sim.x - FRONT == pytest.approx(400, abs=20)
    sim.run(30)
    assert sim.is_back()


@pytest.mark.parametrize("length", [1500.0, 2000.0])
@pytest.mark.parametrize("speed", [-200, -400, -600])
def test_returns_in_front_of_an_obstacle_that_waits_behind_the_area(length, speed):
    # Arrives behind the area when we are already in it
    sim = barred_area(length=length)
    while "BA_LEFT" not in sim.states:
        sim.tick()
    sim.boxes = [Box(3400 + length + 1200, lane="left", speed=speed)]
    sim.run(40)
    assert sim.is_back()
    assert sim.x > sim.boxes[0].position


def test_waits_for_somebody_at_the_far_end_of_the_barred_area():
    # Not visible yet when the sign is detected
    sim = barred_area(Box(6000, lane="left", speed=-200))
    sim.run(60)
    assert sim.is_back()


def test_stays_left_if_the_barred_area_follows_an_obstacle():
    sim = barred_area(Box(2000), start=3300)
    sim.run(40)
    assert sim.states.count("SO_LEFT") == 1
    assert "BA_LEFT" not in sim.states
    assert sim.is_back()


def test_stays_left_if_an_obstacle_follows_the_barred_area():
    sim = barred_area(Box(6400))
    sim.run(45)
    assert sim.states.count("BA_LEFT") == 1
    assert "SO_LEFT" not in sim.states
    assert sim.is_back()


def test_does_not_overtake_at_the_barred_area():
    sim = barred_area(Box(2300, speed=100))
    while sim.boxes[0].position < 3400:
        sim.tick()
        assert "DO_LEFT" not in sim.states
        assert sim.time < 60


def test_remote_control_beside_the_barred_area():
    sim = barred_area()
    while not sim.x > 4000:
        sim.tick()
    sim.sensors.remote_active = True
    sim.run(3)
    sim.sensors.remote_active = False
    sim.tick()
    assert "BA_PASS" in sim.chart.configuration
    sim.run(20)
    assert sim.is_back()


# ---------------------------------------------------------------------------
# Crosswalk
# ---------------------------------------------------------------------------


def crosswalk(*pedestrians, sign=300.0) -> Simulation:
    """A crosswalk from 3000 to 3400."""
    sim = Simulation()
    sim.signs = {SIGNS.CROSSWALK: 3000 - sign}
    sim.pedestrians = list(pedestrians)
    return sim


def test_drives_over_an_empty_crosswalk_without_stopping():
    sim = crosswalk()
    sim.run(3)
    while sim.x < 4000:
        sim.tick()
        assert sim.velocity > 0
        assert sim.time < 60
    assert "CW_PASS" in sim.states
    assert "CW_STOP" not in sim.states
    assert sim.states.count("LANE_FOLLOW") == 1


@pytest.mark.parametrize(("start", "goal"), [(-400, 800), (800, -400)])
def test_lets_a_pedestrian_cross(start, goal):
    sim = crosswalk(Pedestrian(3200, start, goal=goal))
    while "CW_STOP" not in sim.states or sim.velocity > 0:
        sim.tick()
        assert sim.time < 60
    # Rules: at most 150 mm before the crosswalk
    assert 0 < 3000 - sim.x - FRONT < 150
    stopped_at = sim.time
    while sim.velocity == 0:
        sim.tick()
        assert sim.time < stopped_at + 20
    assert sim.time - stopped_at > 3
    assert sim.pedestrians[0].y == pytest.approx(goal, abs=250)
    sim.run(10)
    assert sim.x > 4000
    assert sim.states.count("CW_APPROACH") == 1


def test_waits_if_the_pedestrian_is_beside_the_image():
    # Invisible as soon as we stand, and walks later than usual
    sim = crosswalk(Pedestrian(3200, -400, goal=800))
    look = sim.look
    sim.look = lambda: [
        obj
        for obj in look()
        if sim.velocity or obj.class_id != 10 or -300 < obj.y < 300
    ]
    walk = sim.walk
    sim.walk = lambda: walk() if sim.sensors.standstill_time > 4 else None
    sim.run(40)
    assert "CW_STOP" in sim.states
    assert sim.x > 4000


def test_waits_for_both_pedestrians():
    sim = crosswalk(
        Pedestrian(3150, -400, goal=800), Pedestrian(3250, 800, speed=100, goal=-400)
    )
    sim.run(45)
    assert sim.x > 4000


def test_goes_on_if_the_pedestrian_never_walks():
    sim = crosswalk(Pedestrian(3200, -400))
    while "CW_STOP" not in sim.states or sim.velocity > 0:
        sim.tick()
        assert sim.time < 60
    sim.run(7.5)
    assert sim.velocity == 0
    sim.run(5)
    assert sim.x > 3000


def test_pedestrian_elsewhere_does_not_matter():
    sim = crosswalk(Pedestrian(4500, -400))
    sim.run(25)
    assert "CW_PASS" in sim.states
    assert "CW_STOP" not in sim.states


def test_checks_the_crosswalk_behind_a_dynamic_obstacle():
    sim = crosswalk(Pedestrian(3200, -400, goal=800))
    sim.boxes = [Box(1500, speed=200)]
    while sim.x < 3500:
        sim.tick()
        assert "DO_LEFT" not in sim.states
        assert sim.time < 60
    assert "CW_STOP" in sim.states


# ---------------------------------------------------------------------------
# Intersection
# ---------------------------------------------------------------------------

LINE = 3000.0  # position of the line in front of the intersection
SOLID, DOTTED = CrossingLineType.EGO_SOLID, CrossingLineType.EGO_DOTTED


def wide_image(x: float, y: float) -> bool:
    """Sees traffic from the left early, normally only shortly before it is ahead."""
    return 0 < x < 2500 and abs(y) < 2000


def intersection(
    sign: SIGNS | None = None,
    line: CrossingLineType | None = None,
    *boxes: Box,
    gap: float = 300.0,
    turn: SIGNS | None = None,
) -> Simulation:
    sim = Simulation(*boxes)
    if sign is not None:
        sim.signs[sign] = LINE - gap
    if turn is not None:
        sim.signs[turn] = LINE - 200
    if line is not None:
        sim.line = (line, LINE)
    return sim


def from_right(y: float, speed: float) -> Box:
    """Traffic on the crossing road, in its right lane."""
    return Box(LINE + 550, crossing_y=y, crossing_speed=speed, length=200, width=300)


def from_left(y: float, speed: float) -> Box:
    return Box(LINE + 200, crossing_y=y, crossing_speed=-speed, length=200, width=300)


def stop(sim: Simulation) -> tuple[float, float]:
    """Drive until Smarty has stopped and started again.

    Returns:
        Distance to the line in mm and the time at standstill in seconds.
    """
    sim.run(0.1)
    while sim.velocity > 0:
        sim.tick()
        assert sim.x < LINE + 1000, "has not stopped"
    distance, begin = LINE - sim.x - FRONT, sim.time
    while sim.velocity == 0:
        sim.tick()
        assert sim.time < begin + 40, "does not go on"
    return distance, sim.time - begin


@pytest.mark.parametrize(
    ("sign", "line", "seconds"),
    [
        (SIGNS.STOP, SOLID, 3),
        (SIGNS.STOP, None, 3),  # the crossing detection is off by default
        (SIGNS.GIVE_WAY, DOTTED, 1),
        (SIGNS.GIVE_WAY, None, 1),
        (None, DOTTED, 1),  # priority to the right has no sign
        (SIGNS.STOP, DOTTED, 3),  # trust the sign more than the pattern of the line
    ],
)
def test_stops_at_the_line(sign, line, seconds):
    sim = intersection(sign, line)
    distance, duration = stop(sim)
    assert 0 < distance < 150
    assert seconds <= duration < seconds + 0.5
    sim.run(25)
    assert sim.x > LINE + 1500
    assert sim.states.count("INTERSECTION") == 1
    assert "LANE_FOLLOW" in sim.chart.configuration


@pytest.mark.parametrize("gap", [300.0, 400.0, 500.0])
def test_the_line_corrects_the_estimate_of_the_sign(gap):
    distance, _ = stop(intersection(SIGNS.STOP, SOLID, gap=gap))
    assert distance == pytest.approx(80, abs=10)


def test_never_crosses_the_line_before_stopping_without_a_line_detection():
    distance, _ = stop(intersection(SIGNS.STOP, gap=500.0))
    assert 0 < distance < 300


def test_does_not_stop_on_the_priority_road():
    sim = intersection(SIGNS.PRIORITY)
    sim.run(3)
    while sim.x < LINE + 1500:
        sim.tick()
        assert sim.velocity > 0
        assert sim.time < 60
    assert "X_CROSS" in sim.states


@pytest.mark.parametrize("sign", [SIGNS.STOP, None])
def test_lets_traffic_from_the_right_pass(sign):
    sim = intersection(sign, DOTTED)
    while "X_STOP" not in sim.states:
        sim.tick()
    sim.boxes = [from_right(-1400, 250)]
    stop(sim)
    assert sim.boxes[0].y > 600  # it has crossed both lanes
    sim.run(25)
    assert sim.x > LINE + 1000


def test_lets_traffic_from_the_left_pass_at_a_stop_sign():
    sim = intersection(SIGNS.STOP, SOLID)
    sim.sees = wide_image
    while "X_STOP" not in sim.states:
        sim.tick()
    sim.boxes = [from_left(1600, 250)]
    stop(sim)
    assert sim.boxes[0].y < -200


def test_traffic_from_the_left_waits_for_us_without_a_sign():
    sim = intersection(None, DOTTED, from_left(850, 0))
    sim.sees = wide_image
    _, duration = stop(sim)
    assert duration < 1.5


def test_does_not_wait_for_somebody_who_drives_away():
    sim = intersection(SIGNS.STOP, SOLID)
    sim.sees = wide_image
    while "X_STOP" not in sim.states or sim.velocity > 0:
        sim.tick()
    # 3 s later it is far beyond the middle, but still visible
    sim.boxes = [from_right(300, 200)]
    _, duration = stop(sim)
    assert duration < 3.5


def test_does_not_wait_forever_for_somebody_who_waits_for_us():
    sim = intersection(SIGNS.GIVE_WAY, DOTTED, from_right(-450, 0))
    _, duration = stop(sim)
    assert 9 < duration < 12


def test_never_drives_into_somebody_who_stands_in_the_intersection():
    sim = intersection(SIGNS.GIVE_WAY, DOTTED, from_right(0, 0))
    sim.run(40)
    assert sim.velocity == 0
    assert "X_WAIT" in sim.chart.configuration


@pytest.mark.parametrize(
    ("turn", "waits"),
    [(None, False), (SIGNS.TURN_RIGHT, False), (SIGNS.TURN_LEFT, True)],
)
def test_oncoming_traffic_only_matters_when_turning_left(turn, waits):
    sim = intersection(SIGNS.GIVE_WAY, DOTTED, turn=turn)
    while "X_STOP" not in sim.states or sim.velocity > 0:
        sim.tick()
    sim.boxes = [Box(LINE + 1300, lane="left", speed=-200)]
    sim.run(1.2)
    assert ("X_WAIT" in sim.states) == waits


@pytest.mark.parametrize(
    ("turn", "direction", "light"),
    [(SIGNS.TURN_LEFT, "left", 2), (SIGNS.TURN_RIGHT, "right", 1)],
)
@pytest.mark.parametrize("sign", [SIGNS.STOP, SIGNS.PRIORITY, None])
def test_turns_where_the_sign_says(turn, direction, light, sign):
    # Without the other sign and without a line, the turn sign has to be enough
    sim = intersection(sign, turn=turn)
    while "X_CROSS" not in sim.states:
        sim.tick()
        assert sim.time < 60
    assert sim.events.count("turn_sign_detected") == 1
    assert sim.sent("direction_publisher") == direction
    assert sim.sent("lights_publisher") == light
    assert ("X_STOP" in sim.states) == (sign != SIGNS.PRIORITY)
    sim.run(20)
    assert sim.sent("direction_publisher") == "straight"
    assert sim.sent("lights_publisher") == 0


def test_next_intersection_is_straight_again():
    sim = intersection(SIGNS.STOP, turn=SIGNS.TURN_LEFT)
    sim.run(35)
    assert "LANE_FOLLOW" in sim.chart.configuration
    sim.signs = {SIGNS.PRIORITY: sim.x + 700}
    sim.states.clear()
    while "X_CROSS" not in sim.states:
        sim.tick()
        assert sim.time < 80
    assert sim.sent("direction_publisher") == "straight"


def test_repeated_line_is_not_a_measurement():
    sim = intersection(SIGNS.STOP, SOLID)
    tick = sim.environment.tick
    frozen = []

    def freeze(sensors, active, time):
        # The crossing detection loses the line 500 mm before it
        if LINE - sim.x < 500:
            sim.raw.crossing_lines = frozen
        else:
            frozen[:] = sim.raw.crossing_lines
        return tick(sensors, active, time)

    sim.environment.tick = freeze
    distance, _ = stop(sim)
    assert 0 < distance < 150


def test_follows_a_dynamic_obstacle_to_the_intersection():
    sim = intersection(SIGNS.STOP, SOLID, Box(1500, speed=200))
    distance, _ = stop(sim)
    assert "DO_LEFT" not in sim.states
    assert 0 < distance < 150


def test_remote_control_in_the_intersection():
    sim = intersection(SIGNS.STOP, SOLID)
    while sim.x < LINE + 200:
        sim.tick()
    sim.states.clear()
    sim.sensors.remote_active = True
    sim.run(3)
    sim.sensors.remote_active = False
    sim.run(20)
    assert "X_STOP" not in sim.states
    assert sim.x > LINE + 1000
    assert "LANE_FOLLOW" in sim.chart.configuration


def test_free_drive_crosses_without_stopping():
    sim = Simulation(mode="free_drive")
    sim.signs = {SIGNS.STOP: LINE - 300}
    sim.run(2)
    while sim.x < LINE + 1500:
        sim.tick()
        assert sim.velocity > 0
        assert sim.time < 60
    assert sim.states.count("FD_CROSS") == 1
    assert "FD_DRIVE" in sim.chart.configuration


# ---------------------------------------------------------------------------
# Parking zone and start line
# ---------------------------------------------------------------------------


def parking_zone(*, enabled: bool) -> Simulation:
    """Parking zone with parked cars on both sides, and a stop line after it."""
    sim = Simulation(environment=EnvironmentSettings(parking_enabled=enabled))
    # 20 mm beside the markings, closer is not allowed
    sim.boxes = [Box(1800, crossing_y=-320.0), Box(2500, crossing_y=720.0)]
    sim.signs = {SIGNS.PARKING: 1000, SIGNS.STOP: 5700}
    sim.line = (CrossingLineType.EGO_SOLID, 6000)
    return sim


def test_drives_through_the_parking_zone_while_parking_is_disabled():
    sim = parking_zone(enabled=False)
    while sim.x < 5000:
        sim.tick()
        assert sim.velocity == 0.5
        assert sim.y == 0
    assert "PARKING" not in sim.states


def test_stops_at_the_line_after_searching_in_vain():
    sim = parking_zone(enabled=True)
    # The real order still stands still
    orders = sim.output._orders._orders
    orders["search_parking_spot"] = DrivingOrder("right", 0.3)
    while "X_WAIT" not in sim.states and "X_CROSS" not in sim.states:
        sim.tick()
        assert sim.time < 60
    order = ["PK_SEARCH", "LANE_FOLLOW", "X_APPROACH", "X_STOP"]
    assert [s for s in sim.states if s in order][-4:] == order
    assert 0 < 6000 - sim.x - FRONT <= 150


def test_mission_ends_after_three_laps():
    sim = Simulation()
    sim.start_lines = [400, 8400, 16400, 24400]
    sim.run(45)
    assert sim.events.count("start_line_crossed") == 3
    assert "LAP_3" in sim.chart.configuration
    sim.run(15)
    assert "STOPPED" in sim.chart.configuration
    assert sim.x - REAR == pytest.approx(24400, abs=20)  # the whole car is behind it
