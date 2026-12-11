#!/usr/bin/env python3
import argparse
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from std_msgs.msg import String

from fpv_kursova.gz_obstacle import facing, spawn_box, LENGTH, WIDTH


class T4Obstacle:
    def __init__(self, node, args):
        self.node = node
        self.args = args
        self.odom = None
        self.wp_requested = False
        node.create_subscription(Odometry, "/odometry", self.on_odom, 10)
        node.create_subscription(Log, "/rosout", self.on_log, 100)
        self.notes = node.create_publisher(String, "/mission_annotations", 10)

    def on_log(self, msg):
        if msg.name == "flight_test" and \
                msg.msg == f"Requesting path to waypoint {self.args.wp}":
            self.wp_requested = True

    def on_odom(self, msg):
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def try_spawn(self):
        a = self.args
        if self.odom is None or not self.wp_requested:
            return False
        if math.hypot(a.x - self.odom[0], a.y - self.odom[1]) > a.distance:
            return False
        sx, sy = facing(self.odom, (a.x, a.y), LENGTH, WIDTH)
        if not spawn_box(a.x, a.y, a.name, a.world, sx, sy):
            return False
        note = f"obstacle_spawned ({a.x:.2f}, {a.y:.2f}) wp={a.wp}"
        self.announce(note)
        print(f"SPAWNED {note}")
        return True

    def announce(self, note):
        end = time.monotonic() + 5.0
        while self.notes.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.notes.publish(String(data=note))
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)


def main():
    ap = argparse.ArgumentParser(description="Перешкода, що з'являється перед дроном (T4)")
    ap.add_argument("x", type=float)
    ap.add_argument("y", type=float)
    ap.add_argument("--distance", type=float, default=3.0, help="за скільки метрів до дрона")
    ap.add_argument("--wp", type=int, default=5, help="на шляху до якої точки")
    ap.add_argument("--timeout", type=float, default=480.0)
    ap.add_argument("--world", default="maze")
    ap.add_argument("--name", default="dynamic_obstacle")
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("t4_obstacle")
    obstacle = T4Obstacle(node, args)
    deadline = time.monotonic() + args.timeout
    ok = False
    last_try = 0.0
    try:
        while rclpy.ok() and time.monotonic() < deadline and not ok:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - last_try >= 0.5:
                last_try = time.monotonic()
                ok = obstacle.try_spawn()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not ok:
        print(f"FAIL: дрон не підлетів до ({args.x}, {args.y}) на шляху до P{args.wp}",
              file=sys.stderr)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
