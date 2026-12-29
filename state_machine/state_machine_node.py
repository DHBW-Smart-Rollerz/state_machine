"""The ROS node: runs the statechart 50 times per second."""

import signal
from dataclasses import asdict, fields
from pathlib import Path
from typing import Any, Protocol

import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import ok, try_shutdown
from sismic.clock import SimulatedClock
from sismic.io import import_from_yaml
from smarty_utils.enums import NodeState
from smarty_utils.smarty_node import SmartyNode

from state_machine.input import subscribers
from state_machine.input.controls import Controls, ControlsSettings
from state_machine.input.environment import Environment, EnvironmentSettings
from state_machine.input.raw_data import Event, RawData
from state_machine.input.teams import Teams
from state_machine.logic.interpreter import HarelInterpreter
from state_machine.logic.sensors import Sensors
from state_machine.output import output
from state_machine.output.driving_orders import DrivingSettings
from state_machine.output.output import PUBLISHERS, Output

TICK_PERIOD = 0.02  # seconds, 50 Hz

# All parameters with their defaults. They can be changed in config/ros_params.yaml,
# where "driving.right_lane_speed" is written as right_lane_speed below driving
PARAMETERS = {
    **subscribers.TOPICS,
    **output.TOPICS,
    **{f"controls.{name}": value for name, value in asdict(ControlsSettings()).items()},
    **{
        f"environment.{name}": value
        for name, value in asdict(EnvironmentSettings()).items()
    },
    **{f"driving.{name}": value for name, value in asdict(DrivingSettings()).items()},
    # Let the remote control drive without a speed limit, never in the competition.
    # Not the parameter debug: that one is for logs and must not change the driving
    "remote_unlimited": False,
    # Nobody activates the state machine, so it has to be active from the start
    "state": NodeState.ACTIVE.value,
}


class InputModule(Protocol):
    """What Controls, Environment and Teams have in common."""

    def tick(self, sensors: Sensors, active: set[str], time: float) -> list[Event]:
        """Set fields and return events, see Controls.tick."""
        ...


class StateMachine(SmartyNode):
    """Connects the inputs, the statechart and the output.

    Everything happens in one thread. The subscribers only store the messages, all
    decisions are made in ``tick``. Never wait in there or in a callback, because
    nothing else can run in the meantime.
    """

    def __init__(self):
        """Load the statechart and start the timer."""
        raw = RawData()
        super().__init__(
            "state_machine",
            "state_machine",
            node_parameters=dict(PARAMETERS),
            subscribed_topics=subscribers.Subscribers(raw).topics(),
            published_topics=PUBLISHERS,
        )
        self.sensors = Sensors()
        # SmartyNode has created the publishers as attributes, named like their keys
        self.output = Output(
            {key: getattr(self, key) for key in PUBLISHERS},
            self.sensors,
            self._load_settings(DrivingSettings, "driving"),
        )
        self.inputs: list[InputModule] = [
            Controls(raw, self._load_settings(ControlsSettings, "controls")),
            Environment(raw, self._load_settings(EnvironmentSettings, "environment")),
            Teams(raw),
        ]

        # Sismic does not look at the time on its own, we set it in every tick. So all
        # guards of a tick see the same time, and the tests can control it
        self.sim_clock = SimulatedClock()
        chart_path = Path(self.package_path) / "config" / "smarty.yaml"
        self.sm = HarelInterpreter(
            import_from_yaml(filepath=str(chart_path)),
            initial_context={
                "sensors": self.sensors,
                "output": self.output,
                "debug": self.get_parameter("remote_unlimited").value,
            },
            clock=self.sim_clock,
        )

        # The steady clock never jumps, unlike the system time, which may be corrected
        # while driving. Only a simulation or a rosbag brings its own time
        self._time_source = (
            self.get_clock()
            if self.get_parameter("use_sim_time").value
            else Clock(clock_type=ClockType.STEADY_TIME)
        )
        self._last_time = self._time_source.now()
        self.create_timer(TICK_PERIOD, self._on_timer, clock=self._time_source)

    def _load_settings[T: (ControlsSettings, EnvironmentSettings, DrivingSettings)](
        self, cls: type[T], prefix: str
    ) -> T:
        """Fill a settings class with the parameters below the prefix."""
        # ROS has already checked that the types match the ones of the defaults
        values: dict[str, Any] = {
            field.name: self.get_parameter(f"{prefix}.{field.name}").value
            for field in fields(cls)
        }
        return cls(**values)

    def _on_timer(self) -> None:
        """Run one tick with the time that has passed since the last one."""
        now = self._time_source.now()
        elapsed = (now - self._last_time).nanoseconds / 1e9
        self._last_time = now
        # A rosbag that is played in a loop jumps back, but Sismic raises a ValueError
        # if the time runs backwards. Ignore the jump and go on from there
        self.tick(self.sim_clock.time + max(0.0, elapsed))

    def tick(self, time: float) -> None:
        """Translate the messages, decide and act.

        Step 1, storing the messages, was already done by the subscribers.

        Args:
            time: Seconds since the start of the node, must not decrease.
        """
        # 2. Translate. All inputs see the states from before this tick
        active = set(self.sm.configuration)
        events = []
        for module in self.inputs:
            events += module.tick(self.sensors, active, time)

        # 3. Decide
        self.sim_clock.time = time
        for name, values in events:
            self.sm.queue(name, **values)
        # One event can cause several transitions. The limit only prevents that a
        # mistake in the statechart blocks the node forever
        self.sm.execute(max_steps=100)

        # 4. Act
        self.output.publish(self.sm.configuration)

    def stop(self) -> None:
        """Brake. Without this the car would keep the last speed when the node ends."""
        self.output.drive("brake_immediately")
        self.output.publish(self.sm.configuration)


def main(args: list[str] | None = None) -> None:
    """Run the state machine node.

    Args:
        args: Command line arguments passed to rclpy.
    """
    # By default rclpy closes all connections as soon as Ctrl+C is pressed, then stop()
    # could not send anything. So let Python raise the KeyboardInterrupt instead
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # Treat SIGTERM (kill, systemd) like Ctrl+C, it would end the node without braking
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = StateMachine()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Also reached if an exception ends the node. Ctrl+C arrives twice, because ros2
        # launch passes it on as well. The second one must not interrupt the braking
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if ok():
            node.stop()
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
