"""The methods that smarty.yaml calls as ``output.<name>`` and their publishers."""

from collections.abc import Iterable
from typing import Literal, Protocol

import std_msgs.msg
from smarty_utils.enums import Light, Location

from state_machine.logic.sensors import Sensors
from state_machine.output.driving_orders import (
    DrivingCommand,
    DrivingOrders,
    DrivingSettings,
)

Indicator = Literal["off", "left", "right", "hazard"]

# Both are handed over to SmartyNode, which creates the publishers. The keys are the
# names of the parameters, so every topic can be changed in config/ros_params.yaml
TOPICS = {
    "velocity_publisher": "/control/velocity/target",
    "goal_lane_publisher": "/state_machine/goal_lane",
    "direction_publisher": "/state_machine/path_planning/direction",
    "lights_publisher": "/lights",
    "debug_state_publisher": "/state_machine/debug/state",
}
PUBLISHERS = {
    # key: (message type, QoS depth, None for the default of SmartyNode)
    "velocity_publisher": (std_msgs.msg.Float32, None),
    "goal_lane_publisher": (std_msgs.msg.String, None),
    "direction_publisher": (std_msgs.msg.String, None),
    "lights_publisher": (std_msgs.msg.UInt8, None),
    "debug_state_publisher": (std_msgs.msg.String, None),
}

LIGHTS = {
    "off": Light.NORMAL,
    "left": Light.BLINK_LEFT,
    "right": Light.BLINK_RIGHT,
    "hazard": Light.WARN,
}

GOAL_LANES = {
    "right": Location.RIGHT_LANE.value,
    "left": Location.LEFT_LANE.value,
    # TODO: Placeholder, Location has no value for it. Agree on it with path planning
    "both": "both_lanes",
}


class Publisher(Protocol):
    """The only thing we need from a ROS publisher, lets the tests replace it."""

    def publish(self, msg: object) -> None:
        """Send a message."""


class Output:
    """Collects what the statechart wants and publishes it at the end of the tick.

    The statechart may call several methods in one tick, or change its mind while it
    passes through several states. Therefore the methods only store the request, and
    only the final result is sent by ``publish``.
    """

    def __init__(
        self,
        publishers: dict[str, Publisher],
        sensors: Sensors,
        settings: DrivingSettings | None = None,
    ):
        """Start with standing still, indicators off and no speed limit.

        Args:
            publishers: One publisher for every key in PUBLISHERS.
            sensors: The fields that are also read by the statechart. The output only
                needs the distance, to stop at the right place.
            settings: Speeds and distances of the driving orders, None for the defaults.
        """
        self._publishers = publishers
        self._sensors = sensors
        self._orders = DrivingOrders(settings)
        self._limit_active = False
        self._light = LIGHTS["off"]
        # Lane that was published last, kept while Smarty does not follow a lane
        self._goal_lane = GOAL_LANES["right"]
        # TODO: Only stored. There is no topic for the colours of the modes and none to
        # ask the navigation for a route yet
        self._light_code: tuple[str | None, bool] = (None, False)
        self._route_target: int | None = None

    # ---------------------------------------------------------------------------
    # Called by smarty.yaml
    # ---------------------------------------------------------------------------

    def drive(self, order: str) -> None:
        """Change the driving order.

        Args:
            order: Name of the order, see driving_orders.py.
        """
        self._orders.start(order)

    def indicator(self, direction: Indicator) -> None:
        """Switch the indicators.

        Args:
            direction: The side to indicate, 'hazard' for both or 'off'.
        """
        self._light = LIGHTS[direction]

    def light_code(self, code: str | None, *, blinking: bool = False) -> None:
        """Show the colour of the selected mode.

        Args:
            code: The mode, 'stopped', or None if no mode was selected yet.
            blinking: Blink instead of showing the colour permanently.
        """
        self._light_code = (code, blinking)

    def speed_limit(self, active: bool) -> None:
        """Obey the speed limit from now on, or no longer.

        Args:
            active: Smarty is in a zone with a speed limit.
        """
        self._limit_active = active

    def plan_route(self, target_id: int) -> None:
        """Ask the navigation for the shortest route to a landmark.

        Args:
            target_id: ID of the landmark.
        """
        self._route_target = target_id

    # ---------------------------------------------------------------------------
    # Called by node.py
    # ---------------------------------------------------------------------------

    def publish(self, active_states: Iterable[str] = ()) -> None:
        """Send everything that was requested, once at the end of every tick.

        Args:
            active_states: Names of the active states, only for debugging.
        """
        command = self._orders.update(
            self._sensors.distance, limit_active=self._limit_active
        )
        if command.lane is not None:
            self._goal_lane = GOAL_LANES[command.lane]

        self._send("velocity_publisher", std_msgs.msg.Float32(data=_velocity(command)))
        self._send("goal_lane_publisher", std_msgs.msg.String(data=self._goal_lane))
        self._send("direction_publisher", std_msgs.msg.String(data=command.direction))
        self._send("lights_publisher", std_msgs.msg.UInt8(data=self._light.value))
        self._send(
            "debug_state_publisher", std_msgs.msg.String(data=", ".join(active_states))
        )
        # TODO: Nobody publishes /path_planning/target/pose, which the lateral control
        # needs to steer. Decide whether this node or the path planning calculates it.
        # command.lane is None means straight ahead, the old pose for that was 0, 0, 0

    def _send(self, key: str, msg: object) -> None:
        """Publish a message with the publisher of the given key."""
        self._publishers[key].publish(msg)


def _velocity(command: DrivingCommand) -> float:
    """Return the target speed for the embedded board in m/s.

    It is not clear how the board uses the target speed while the remote control
    drives. If it is the speed to reach, any other value than 0 would make Smarty drive
    off on its own. Therefore 0 is sent, and the board has to enforce the 0.3 m/s.
    """
    # TODO: Clarify with the embedded team, then send command.speed if it is a limit
    return 0.0 if command.remote else command.speed
