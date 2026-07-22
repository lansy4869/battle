#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/foxy/setup.bash
source /home/jetson/slash_ws/install/setup.bash

case "${1:-status}" in
  arm)
    ros2 service call /mapless_reactive/arm std_srvs/srv/SetBool '{data: true}'
    ;;
  disarm)
    ros2 service call /mapless_reactive/arm std_srvs/srv/SetBool '{data: false}'
    ;;
  status)
    systemctl --user --no-pager status mapless-reactive.service
    # ROS 2 Foxy's CLI has no `topic echo --once`, so receive one diagnostic
    # directly with a bounded wait.
    python3 - <<'PY'
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node

rclpy.init()
node = Node('mapless_control_status_once')
received = []


def callback(message):
    if not message.status or received:
        return
    status = message.status[0]
    print('planner: %s' % status.message)
    for item in status.values:
        print('  %s=%s' % (item.key, item.value))
    received.append(True)


node.create_subscription(
    DiagnosticArray, '/mapless_reactive/status', callback, 10)
deadline = time.monotonic() + 3.0
while rclpy.ok() and not received and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
node.destroy_node()
rclpy.shutdown()
if not received:
    raise SystemExit('planner status unavailable after 3 seconds')
PY
    ;;
  *)
    echo "usage: $0 {arm|disarm|status}" >&2
    exit 2
    ;;
esac
