#!/usr/bin/env python3
"""Real-time terminal dashboard for four independent F1TENTH odometry topics.

Read-only: publishes nothing and does not interfere with the simulator/gate.
"""
from __future__ import annotations

import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

TOPICS = {
    "EGO": "/ego_racecar/odom",
    "OPP1": "/opp_racecar/odom",
    "OPP2": "/opp_racecar2/odom",
    "OPP3": "/opp_racecar3/odom",
}


class FourOdomMonitor(Node):
    def __init__(self):
        super().__init__("fourcars_odometry_monitor")
        self.latest = {}
        self.subscriptions_list = []
        for name, topic in TOPICS.items():
            self.subscriptions_list.append(self.create_subscription(
                Odometry, topic, lambda msg, robot=name: self.receive(robot, msg), 10))
        self.create_timer(1.0, self.show)
        print("LIVE ODOMETRY | EGO, OPP1, OPP2, OPP3 | Ctrl+C to quit")

    def receive(self, robot, msg):
        pose = msg.pose.pose
        orientation = pose.orientation
        yaw = math.atan2(
            2 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1 - 2 * (orientation.y ** 2 + orientation.z ** 2))
        v = msg.twist.twist.linear
        self.latest[robot] = (time.monotonic(), pose.position.x,
                              pose.position.y, math.degrees(yaw),
                              math.hypot(v.x, v.y))

    def show(self):
        now = time.monotonic()
        print("\nROBOT   X (m)     Y (m)     YAW (deg)    SPEED (m/s)   STATUS")
        for name in TOPICS:
            data = self.latest.get(name)
            if not data:
                print(f"{name:<6}  waiting for odometry...")
            else:
                t, x, y, yaw, speed = data
                status = "OK" if now - t < 2.0 else "STALE"
                print(f"{name:<6}  {x:>8.2f}  {y:>8.2f}   "
                      f"{yaw:>9.1f}    {speed:>10.2f}   {status}")


def main():
    rclpy.init()
    node = FourOdomMonitor()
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
