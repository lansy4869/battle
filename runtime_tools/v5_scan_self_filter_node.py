#!/usr/bin/env python3
"""Filter the raised-wheel rig footprint from a raw LaserScan."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt32

from v5_scan_self_filter_core import mask_self_occlusion


class V5ScanSelfFilter(Node):
    def __init__(self):
        super().__init__("v5_scan_self_filter")
        self.declare_parameter("input_topic", "/scan_raw")
        self.declare_parameter("output_topic", "/scan")
        self.declare_parameter("sector_min_angle_rad", -3.2)
        self.declare_parameter("sector_max_angle_rad", 3.2)
        self.declare_parameter("self_range_max_m", 0.45)
        self._sector_min = float(
            self.get_parameter("sector_min_angle_rad").value
        )
        self._sector_max = float(
            self.get_parameter("sector_max_angle_rad").value
        )
        self._self_range_max = float(
            self.get_parameter("self_range_max_m").value
        )
        self._publisher = self.create_publisher(
            LaserScan,
            str(self.get_parameter("output_topic").value),
            qos_profile_sensor_data,
        )
        self._masked_count_publisher = self.create_publisher(
            UInt32,
            "/v5_hw/scan_self_masked_count",
            10,
        )
        self.create_subscription(
            LaserScan,
            str(self.get_parameter("input_topic").value),
            self._callback,
            qos_profile_sensor_data,
        )
        self.get_logger().warn(
            "RAISED-WHEEL-ONLY radial self filter active: "
            "angle=[%.3f, %.3f] rad, range<=%.3f m"
            % (self._sector_min, self._sector_max, self._self_range_max)
        )

    def _callback(self, msg):
        filtered, masked_count = mask_self_occlusion(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            self._sector_min,
            self._sector_max,
            self._self_range_max,
        )
        output = LaserScan()
        output.header = msg.header
        output.angle_min = msg.angle_min
        output.angle_max = msg.angle_max
        output.angle_increment = msg.angle_increment
        output.time_increment = msg.time_increment
        output.scan_time = msg.scan_time
        output.range_min = msg.range_min
        output.range_max = msg.range_max
        output.ranges = filtered
        output.intensities = list(msg.intensities)
        self._publisher.publish(output)
        count_msg = UInt32()
        count_msg.data = int(masked_count)
        self._masked_count_publisher.publish(count_msg)


def main(args=None):
    rclpy.init(args=args)
    node = V5ScanSelfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
