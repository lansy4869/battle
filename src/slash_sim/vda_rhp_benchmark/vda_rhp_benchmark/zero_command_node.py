"""A subscription-free zero command publisher for harness validation."""

from typing import Any, Optional, Sequence

from ackermann_msgs.msg import AckermannDriveStamped
import rclpy
from rclpy.node import Node


DEFAULT_OUTPUT_TOPIC = "/drive_vda_shadow"
PUBLISH_FREQUENCY_HZ = 20.0


def make_zero_command() -> AckermannDriveStamped:
    """Create a finite stationary Ackermann command."""
    message = AckermannDriveStamped()
    message.drive.steering_angle = 0.0
    message.drive.steering_angle_velocity = 0.0
    message.drive.speed = 0.0
    message.drive.acceleration = 0.0
    message.drive.jerk = 0.0
    return message


class ZeroCommandIO:
    """Install only the publisher and wall-clock timer on a node-like object."""

    def __init__(
        self,
        node: Any,
        output_topic: str = DEFAULT_OUTPUT_TOPIC,
        frequency_hz: float = PUBLISH_FREQUENCY_HZ,
    ) -> None:
        if not isinstance(output_topic, str) or not output_topic.startswith("/"):
            raise ValueError("output_topic must be an absolute topic")
        if frequency_hz <= 0.0:
            raise ValueError("frequency_hz must be positive")
        self.publisher = node.create_publisher(
            AckermannDriveStamped, output_topic, 10
        )
        self.timer = node.create_timer(1.0 / frequency_hz, self.publish)

    def publish(self) -> None:
        self.publisher.publish(make_zero_command())


class ZeroCommandNode(Node):
    """ROS adapter with no perception, localization, map, or clock inputs."""

    def __init__(self) -> None:
        super().__init__("vda_rhp_zero_command")
        self.declare_parameter("output_topic", DEFAULT_OUTPUT_TOPIC)
        output_topic = self.get_parameter("output_topic").value
        self.io = ZeroCommandIO(self, output_topic=output_topic)


def main(argv: Optional[Sequence[str]] = None) -> None:
    rclpy.init(args=argv)
    node = ZeroCommandNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
