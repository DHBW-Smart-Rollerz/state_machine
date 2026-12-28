import rclpy
from rclpy.executors import ExternalShutdownException
from smarty_utils.smarty_node import SmartyNode


class StateMachine(SmartyNode):
    """State machine of the vehicle."""

    def __init__(self):
        """Initialize the state machine."""
        super().__init__(
            "state_machine",
            "state_machine",
            node_parameters={"debug": False},
        )


def main(args: list[str] | None = None) -> None:
    """Run the state machine node.

    Args:
        args: Command line arguments passed to rclpy.
    """
    rclpy.init(args=args)
    node = StateMachine()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        # The ROS 2 launch system may have shut down the context already
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
