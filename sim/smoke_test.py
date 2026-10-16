"""Smoke test for the running sim: check the camera streams, SLAM tracks and the TurtleBot3 drives.

Run inside the sim environment while sim.launch.py is up; prints a Markdown
report and exits non-zero if SLAM never publishes a pose or never moves, or
if the TurtleBot3 travels less than --min-tb3-distance (skip with --no-turtlebot3).

    python3 sim/smoke_test.py --duration 90
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan


class Monitor(Node):
    def __init__(self, turtlebot3: bool):
        super().__init__("smoke_test")
        self.counts = {"/camera/image_raw": 0, "/imu": 0, "/slam/pose": 0}
        self.max_distance = 0.0
        self.tb3_distance = 0.0  # path length driven, from odometry
        self.tb3_last = None
        self.create_subscription(Image, "/camera/image_raw", self._count("/camera/image_raw"), qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu", self._count("/imu"), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/slam/pose", self._on_pose, 10)
        if turtlebot3:
            self.counts.update({"/tb3/odom": 0, "/tb3/scan": 0})
            self.create_subscription(Odometry, "/tb3/odom", self._on_odom, 10)
            self.create_subscription(LaserScan, "/tb3/scan", self._count("/tb3/scan"), qos_profile_sensor_data)

    def _count(self, topic):
        def callback(_msg):
            self.counts[topic] += 1
        return callback

    def _on_pose(self, msg: PoseStamped) -> None:
        self.counts["/slam/pose"] += 1
        p = msg.pose.position
        self.max_distance = max(self.max_distance, math.sqrt(p.x**2 + p.y**2 + p.z**2))

    def _on_odom(self, msg: Odometry) -> None:
        self.counts["/tb3/odom"] += 1
        p = msg.pose.pose.position
        if self.tb3_last is not None:
            self.tb3_distance += math.hypot(p.x - self.tb3_last[0], p.y - self.tb3_last[1])
        self.tb3_last = (p.x, p.y)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=90.0, help="seconds to listen")
    parser.add_argument("--startup-timeout", type=float, default=180.0)
    parser.add_argument("--no-turtlebot3", dest="turtlebot3", action="store_false")
    parser.add_argument("--min-tb3-distance", type=float, default=1.0, help="metres the TurtleBot3 must drive")
    args = parser.parse_args()

    rclpy.init()
    node = Monitor(args.turtlebot3)
    start = time.monotonic()
    # Wait for the first pose (Gazebo + rendering can take a while to start).
    while node.counts["/slam/pose"] == 0 and time.monotonic() - start < args.startup_timeout:
        rclpy.spin_once(node, timeout_sec=0.5)
    startup = time.monotonic() - start

    listen_start = time.monotonic()
    while node.counts["/slam/pose"] and time.monotonic() - listen_start < args.duration:
        rclpy.spin_once(node, timeout_sec=0.5)
    listened = time.monotonic() - listen_start

    slam_ok = node.counts["/slam/pose"] > 0 and node.max_distance > 0.0
    tb3_ok = not args.turtlebot3 or node.tb3_distance >= args.min_tb3_distance
    ok = slam_ok and tb3_ok
    print(f"### {'✅' if ok else '❌'} Gazebo sim smoke test\n")
    print(f"First SLAM pose after {startup:.0f}s; then listened for {listened:.0f}s.\n")
    print("| Topic | Messages | Rate |\n|---|---|---|")
    for topic, n in node.counts.items():
        print(f"| `{topic}` | {n} | {n / max(listened + startup, 1e-9):.1f} Hz |")
    print(f"\nMax SLAM distance from start: {node.max_distance:.3f} (map units, up to scale)")
    if args.turtlebot3:
        print(f"\nTurtleBot3 odometry distance driven: {node.tb3_distance:.2f} m")
    if not slam_ok:
        print("\nFAIL: " + ("no pose published" if not node.counts["/slam/pose"] else "pose never moved"))
    if not tb3_ok:
        print(f"\nFAIL: TurtleBot3 drove {node.tb3_distance:.2f} m < {args.min_tb3_distance} m")

    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
