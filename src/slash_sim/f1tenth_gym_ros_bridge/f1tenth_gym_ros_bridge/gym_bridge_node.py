#!/usr/bin/env python3
"""Bridge f1tenth_gym into ROS 2 topics used by battle_fast2 and RViz."""

import math
import os
from pathlib import Path

import gym
import numpy as np
import rclpy
import yaml
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point, PoseStamped, Quaternion, TransformStamped, Vector3
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from PIL import Image
from rclpy.node import Node
from rclpy.qos import QoSProfile
try:
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
except ImportError:  # Foxy names these enums with a QoS prefix.
    from rclpy.qos import QoSDurabilityPolicy as DurabilityPolicy
    from rclpy.qos import QoSReliabilityPolicy as ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

import f110_gym  # noqa: F401 - registers f110-v0 with gym


def yaw_to_quaternion(yaw):
    half = 0.5 * float(yaw)
    return Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))


class F1TenthGymBridge(Node):
    """Run f1tenth_gym and expose a small ROS graph for planning and RViz."""

    def __init__(self):
        super().__init__("f1tenth_gym_bridge")

        self.declare_parameter("map_base", "/workspace/End2Race/f1tenth_racetracks/Spielberg/Spielberg_map")
        self.declare_parameter("map_ext", ".png")
        self.declare_parameter("centerline_csv", "/workspace/End2Race/f1tenth_racetracks/Spielberg/Spielberg_centerline.csv")
        self.declare_parameter("start_index", 1)
        self.declare_parameter("timestep", 0.01)
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("racing_scan_topic", "/scan_racing")
        self.declare_parameter("drive_topic", "/drive")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("path_topic", "/f1tenth_gym/path")
        self.declare_parameter("centerline_marker_topic", "/f1tenth_gym/centerline_marker")
        self.declare_parameter("car_marker_topic", "/f1tenth_gym/car_marker")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("laser_frame", "laser")
        self.declare_parameter("publish_full_scan", True)
        self.declare_parameter("publish_racing_scan", True)
        self.declare_parameter("racing_half_angle_deg", 90.0)
        self.declare_parameter("racing_beams", 181)
        self.declare_parameter("vehicle_length", 0.50)
        self.declare_parameter("vehicle_width", 0.29)
        self.declare_parameter("laser_x_offset", 0.12)
        self.declare_parameter("auto_reset_on_collision", False)
        self.declare_parameter("map_publish_period", 1.0)

        self.map_base = str(self.get_parameter("map_base").value)
        self.map_ext = str(self.get_parameter("map_ext").value)
        self.centerline_csv = str(self.get_parameter("centerline_csv").value)
        self.timestep = float(self.get_parameter("timestep").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.laser_frame = str(self.get_parameter("laser_frame").value)
        self.vehicle_length = float(self.get_parameter("vehicle_length").value)
        self.vehicle_width = float(self.get_parameter("vehicle_width").value)
        self.laser_x_offset = float(self.get_parameter("laser_x_offset").value)
        self.auto_reset_on_collision = bool(self.get_parameter("auto_reset_on_collision").value)
        self.publish_full_scan = bool(self.get_parameter("publish_full_scan").value)
        self.publish_racing_scan = bool(self.get_parameter("publish_racing_scan").value)
        self.racing_half_angle = math.radians(float(self.get_parameter("racing_half_angle_deg").value))
        self.racing_beams = int(self.get_parameter("racing_beams").value)

        self.centerline = self._load_centerline(self.centerline_csv)
        self.start_pose = self._start_pose_from_centerline(
            self.centerline, int(self.get_parameter("start_index").value)
        )

        self.env = gym.make(
            "f110-v0",
            map=self.map_base,
            map_ext=self.map_ext,
            num_agents=1,
            timestep=self.timestep,
        )
        self.obs, _, self.done, _ = self.env.reset(poses=self.start_pose.copy())
        self.last_drive = np.array([[0.0, 0.0]], dtype=np.float64)
        self.sim_step = 0

        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1)
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.scan_pub = self.create_publisher(
            LaserScan, str(self.get_parameter("scan_topic").value), best_effort
        )
        self.racing_scan_pub = self.create_publisher(
            LaserScan, str(self.get_parameter("racing_scan_topic").value), best_effort
        )
        self.odom_pub = self.create_publisher(Odometry, str(self.get_parameter("odom_topic").value), 10)
        self.map_pub = self.create_publisher(OccupancyGrid, str(self.get_parameter("map_topic").value), latched)
        self.path_pub = self.create_publisher(NavPath, str(self.get_parameter("path_topic").value), 10)
        self.centerline_marker_pub = self.create_publisher(
            Marker, str(self.get_parameter("centerline_marker_topic").value), latched
        )
        self.car_marker_pub = self.create_publisher(
            Marker, str(self.get_parameter("car_marker_topic").value), 10
        )
        self.drive_sub = self.create_subscription(
            AckermannDriveStamped,
            str(self.get_parameter("drive_topic").value),
            self._drive_callback,
            10,
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.occupancy_grid = self._load_occupancy_grid(self.map_base + ".yaml")
        self.path_msg = NavPath()
        self.path_msg.header.frame_id = self.map_frame

        self.create_timer(self.timestep, self._step)
        self.create_timer(float(self.get_parameter("map_publish_period").value), self._publish_static_visuals)
        self._publish_static_visuals()

        self.get_logger().info(
            "f1tenth_gym bridge running: map=%s scan=/scan racing_scan=/scan_racing drive=/drive"
            % self.map_base
        )

    def _drive_callback(self, msg):
        steer = float(np.clip(msg.drive.steering_angle, -math.pi / 4.0, math.pi / 4.0))
        speed = float(np.clip(msg.drive.speed, -1.0, 8.0))
        self.last_drive = np.array([[steer, speed]], dtype=np.float64)

    def _step(self):
        self.obs, _, self.done, _ = self.env.step(self.last_drive)
        self.sim_step += 1
        if self.done or bool(self.obs["collisions"][0]):
            self.get_logger().warn(
                "gym episode ended: done=%s collision=%s"
                % (self.done, bool(self.obs["collisions"][0]))
            )
            if self.auto_reset_on_collision:
                self.obs, _, self.done, _ = self.env.reset(poses=self.start_pose.copy())
                self.last_drive = np.array([[0.0, 0.0]], dtype=np.float64)

        stamp = self.get_clock().now().to_msg()
        self._publish_tf(stamp)
        self._publish_odom(stamp)
        self._publish_scans(stamp)
        self._publish_car_marker(stamp)
        self._publish_path(stamp)

    def _publish_scans(self, stamp):
        ranges = np.asarray(self.obs["scans"][0], dtype=np.float64)
        fov = 6.28
        angle_min = -0.5 * fov
        angle_increment = fov / max(ranges.size - 1, 1)

        if self.publish_full_scan:
            msg = self._make_scan_msg(
                ranges=ranges,
                stamp=stamp,
                angle_min=angle_min,
                angle_increment=angle_increment,
            )
            self.scan_pub.publish(msg)

        if self.publish_racing_scan:
            full_angles = angle_min + np.arange(ranges.size, dtype=np.float64) * angle_increment
            target_angles = np.linspace(-self.racing_half_angle, self.racing_half_angle, self.racing_beams)
            racing_ranges = np.interp(target_angles, full_angles, ranges)
            racing_msg = self._make_scan_msg(
                ranges=racing_ranges,
                stamp=stamp,
                angle_min=-self.racing_half_angle,
                angle_increment=(2.0 * self.racing_half_angle) / max(self.racing_beams - 1, 1),
            )
            self.racing_scan_pub.publish(racing_msg)

    def _make_scan_msg(self, ranges, stamp, angle_min, angle_increment):
        msg = LaserScan()
        msg.header.stamp = stamp
        msg.header.frame_id = self.laser_frame
        msg.angle_min = float(angle_min)
        msg.angle_increment = float(angle_increment)
        msg.angle_max = float(angle_min + angle_increment * (len(ranges) - 1))
        msg.time_increment = 0.0
        msg.scan_time = float(self.timestep)
        msg.range_min = 0.0
        msg.range_max = 30.0
        msg.ranges = [float(x) for x in ranges]
        return msg

    def _publish_odom(self, stamp):
        x = float(self.obs["poses_x"][0])
        y = float(self.obs["poses_y"][0])
        yaw = float(self.obs["poses_theta"][0])
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.map_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation = yaw_to_quaternion(yaw)
        odom.twist.twist.linear.x = float(self.obs["linear_vels_x"][0])
        odom.twist.twist.linear.y = float(self.obs["linear_vels_y"][0])
        odom.twist.twist.angular.z = float(self.obs["ang_vels_z"][0])
        self.odom_pub.publish(odom)

    def _publish_tf(self, stamp):
        x = float(self.obs["poses_x"][0])
        y = float(self.obs["poses_y"][0])
        yaw = float(self.obs["poses_theta"][0])

        base_tf = TransformStamped()
        base_tf.header.stamp = stamp
        base_tf.header.frame_id = self.map_frame
        base_tf.child_frame_id = self.base_frame
        base_tf.transform.translation = Vector3(x=x, y=y, z=0.0)
        base_tf.transform.rotation = yaw_to_quaternion(yaw)

        laser_tf = TransformStamped()
        laser_tf.header.stamp = stamp
        laser_tf.header.frame_id = self.base_frame
        laser_tf.child_frame_id = self.laser_frame
        laser_tf.transform.translation = Vector3(x=self.laser_x_offset, y=0.0, z=0.10)
        laser_tf.transform.rotation = yaw_to_quaternion(0.0)
        self.tf_broadcaster.sendTransform([base_tf, laser_tf])

    def _publish_car_marker(self, stamp):
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.base_frame
        marker.ns = "f1tenth_gym"
        marker.id = 1
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 0.05
        marker.pose.orientation = yaw_to_quaternion(0.0)
        marker.scale.x = self.vehicle_length
        marker.scale.y = self.vehicle_width
        marker.scale.z = 0.10
        marker.color = ColorRGBA(r=0.1, g=0.45, b=1.0, a=0.85)
        self.car_marker_pub.publish(marker)

    def _publish_path(self, stamp):
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.map_frame
        pose.pose.position.x = float(self.obs["poses_x"][0])
        pose.pose.position.y = float(self.obs["poses_y"][0])
        pose.pose.orientation = yaw_to_quaternion(float(self.obs["poses_theta"][0]))
        self.path_msg.header.stamp = stamp
        self.path_msg.poses.append(pose)
        if len(self.path_msg.poses) > 2000:
            self.path_msg.poses = self.path_msg.poses[-2000:]
        self.path_pub.publish(self.path_msg)

    def _publish_static_visuals(self):
        stamp = self.get_clock().now().to_msg()
        self.occupancy_grid.header.stamp = stamp
        self.map_pub.publish(self.occupancy_grid)
        self.centerline_marker_pub.publish(self._centerline_marker(stamp))

    def _centerline_marker(self, stamp):
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.map_frame
        marker.ns = "f1tenth_gym"
        marker.id = 2
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.08
        marker.color = ColorRGBA(r=0.05, g=0.95, b=0.25, a=0.95)
        marker.points = [Point(x=float(p[0]), y=float(p[1]), z=0.03) for p in self.centerline[:, :2]]
        return marker

    def _load_occupancy_grid(self, yaml_path):
        with open(yaml_path, "r", encoding="utf-8") as stream:
            metadata = yaml.safe_load(stream)

        image_path = metadata["image"]
        if not os.path.isabs(image_path):
            image_path = str(Path(yaml_path).parent / image_path)
        image = Image.open(image_path).convert("L")
        pixels = np.asarray(image, dtype=np.float32)
        pixels = np.flipud(pixels)

        negate = int(metadata.get("negate", 0))
        occupied_thresh = float(metadata.get("occupied_thresh", 0.65))
        free_thresh = float(metadata.get("free_thresh", 0.196))
        if negate:
            occ_prob = pixels / 255.0
        else:
            occ_prob = (255.0 - pixels) / 255.0

        data = np.full(occ_prob.shape, -1, dtype=np.int8)
        data[occ_prob > occupied_thresh] = 100
        data[occ_prob < free_thresh] = 0

        grid = OccupancyGrid()
        grid.header.frame_id = self.map_frame
        grid.info.resolution = float(metadata["resolution"])
        grid.info.width = int(pixels.shape[1])
        grid.info.height = int(pixels.shape[0])
        origin = metadata["origin"]
        grid.info.origin.position.x = float(origin[0])
        grid.info.origin.position.y = float(origin[1])
        grid.info.origin.orientation.w = 1.0
        grid.data = [int(v) for v in data.reshape(-1)]
        return grid

    @staticmethod
    def _load_centerline(centerline_csv):
        centerline = np.loadtxt(centerline_csv, delimiter=",", comments="#")
        if centerline.ndim != 2 or centerline.shape[1] < 2:
            raise ValueError("centerline CSV must contain at least x,y columns")
        return centerline

    @staticmethod
    def _start_pose_from_centerline(centerline, start_index):
        idx = int(start_index) % len(centerline)
        nxt = (idx + 1) % len(centerline)
        x, y = centerline[idx, :2]
        nx, ny = centerline[nxt, :2]
        yaw = math.atan2(float(ny - y), float(nx - x))
        return np.array([[float(x), float(y), float(yaw)]], dtype=np.float64)


def main(args=None):
    rclpy.init(args=args)
    node = F1TenthGymBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
