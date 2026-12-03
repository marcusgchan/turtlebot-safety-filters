#!/usr/bin/env python3
"""Measure yaw_rate_gain for hj_filter_pkg/config/robot.json.

Commands a fixed-rate, fixed-duration turn, reads /robot_pose before and after via rclpy
directly (no CLI job control, no manual quaternion math), and prints the gain to put in
robot.json. Stops the robot reliably even on error or Ctrl-C (see the `finally` block).

Needs AMCL localised and robot_pose_publisher running (/robot_pose must be live) before you run
this -- it will wait up to 10s for a pose and fail with a clear error otherwise.

Usage:
    python3 calibrate_yaw_rate_gain.py                        # 0.3 rad/s for 5s (defaults)
    python3 calibrate_yaw_rate_gain.py --angular-speed 0.5 --duration 8
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_to_pi(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class YawCalibrator(Node):
    def __init__(self):
        super().__init__("yaw_rate_calibrator")
        self.latest_yaw = None
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(PoseStamped, "/robot_pose", self._on_pose, 10)

    def _on_pose(self, msg):
        self.latest_yaw = yaw_from_quaternion(msg.pose.orientation)

    def wait_for_fresh_pose(self, timeout=10.0):
        self.latest_yaw = None
        start = time.time()
        while rclpy.ok() and self.latest_yaw is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - start > timeout:
                raise RuntimeError(
                    "No /robot_pose received in time -- is AMCL localised and "
                    "robot_pose_publisher running?"
                )
        return self.latest_yaw

    def publish_for(self, angular_z, seconds, rate_hz=10.0):
        msg = Twist()
        msg.angular.z = angular_z
        end = time.time() + seconds
        while rclpy.ok() and time.time() < end:
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=1.0 / rate_hz)

    def stop(self, seconds=1.0):
        self.publish_for(0.0, seconds)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--angular-speed", type=float, default=0.3, help="commanded rad/s")
    parser.add_argument("--duration", type=float, default=5.0, help="turn duration, seconds")
    args = parser.parse_args()

    rclpy.init()
    node = YawCalibrator()
    try:
        print("Waiting for /robot_pose ...")
        yaw_before = node.wait_for_fresh_pose()
        print(f"yaw before: {math.degrees(yaw_before):.2f} deg")

        print(f"Turning at {args.angular_speed} rad/s for {args.duration}s ...")
        node.publish_for(args.angular_speed, args.duration)

        print("Stopping ...")
        node.stop(1.0)

        yaw_after = node.wait_for_fresh_pose()
        print(f"yaw after: {math.degrees(yaw_after):.2f} deg")

        commanded = args.angular_speed * args.duration
        measured = wrap_to_pi(yaw_after - yaw_before)
        gain = measured / commanded if commanded != 0 else float("nan")

        print()
        print(f"commanded_yaw_change = {commanded:.4f} rad ({math.degrees(commanded):.2f} deg)")
        print(f"measured_yaw_change  = {measured:.4f} rad ({math.degrees(measured):.2f} deg)")
        print(f"yaw_rate_gain = {gain:.4f}")
        print()
        print(f'Put "yaw_rate_gain": {gain:.4f} in hj_filter_pkg/config/robot.json')
    finally:
        node.stop(1.0)  # guaranteed stop, even on error or Ctrl-C
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
