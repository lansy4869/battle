#!/usr/bin/env python3
"""Wait for a continuous joystick deadman hold, then request guard arming."""

import argparse
import json
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool


class WaitAndArm(Node):
    def __init__(self, button, hold_s):
        super().__init__("v5_hardware_wait_and_arm")
        self.button = int(button)
        self.hold_s = float(hold_s)
        self.pressed = False
        self.pressed_since_s = None
        self.joy_count = 0
        self.create_subscription(Joy, "/joy", self._joy, 10)
        self.client = self.create_client(SetBool, "/v5_hardware_guard/arm")

    @staticmethod
    def now_s():
        return time.monotonic()

    def _joy(self, msg):
        self.joy_count += 1
        pressed = (
            0 <= self.button < len(msg.buttons)
            and bool(msg.buttons[self.button])
        )
        if pressed and not self.pressed:
            self.pressed_since_s = self.now_s()
        elif not pressed:
            self.pressed_since_s = None
        self.pressed = pressed

    def held_long_enough(self):
        return (
            self.pressed
            and self.pressed_since_s is not None
            and self.now_s() - self.pressed_since_s >= self.hold_s
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--button", type=int, default=5)
    parser.add_argument("--hold", type=float, default=0.75)
    parser.add_argument("--timeout", type=float, default=45.0)
    parsed = parser.parse_args()

    rclpy.init()
    node = WaitAndArm(parsed.button, parsed.hold)
    deadline = time.monotonic() + max(1.0, parsed.timeout)
    report = {
        "armed": False,
        "button": parsed.button,
        "required_hold_s": parsed.hold,
        "joy_count": 0,
        "message": "timeout_waiting_for_deadman",
    }
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if not node.held_long_enough():
                continue
            if not node.client.wait_for_service(timeout_sec=0.1):
                continue
            request = SetBool.Request()
            request.data = True
            future = node.client.call_async(request)
            response_deadline = time.monotonic() + 3.0
            while (
                rclpy.ok()
                and not future.done()
                and time.monotonic() < response_deadline
            ):
                rclpy.spin_once(node, timeout_sec=0.02)
            if not future.done():
                report["message"] = "arm_service_timeout"
                break
            response = future.result()
            report["armed"] = bool(response.success)
            report["message"] = str(response.message)
            break
        report["joy_count"] = node.joy_count
        print(json.dumps(report, indent=2, sort_keys=True))
        return 0 if report["armed"] else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
