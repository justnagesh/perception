"""Smoke test for the running sim: check the camera streams and SLAM tracks.

Run inside the sim environment while sim.launch.py is up; prints a Markdown
report and exits non-zero if SLAM never publishes a pose or never moves.

    python3 sim/smoke_test.py --duration 90
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu


class Monitor(Node):
    def __init__(self):
        super().__init__("smoke_test")
        self.counts = {"/camera/image_raw": 0, "/imu": 0, "/slam/pose": 0}
        self.max_distance = 0.0
        self.create_subscription(Image, "/camera/image_raw", self._count("/camera/image_raw"), qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu", self._count("/imu"), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/slam/pose", self._on_pose, 10)

    def _count(self, topic):
        def callback(_msg):
            self.counts[topic] += 1
        return callback

    def _on_pose(self, msg: PoseStamped) -> None:
        self.counts["/slam/pose"] += 1
        p = msg.pose.position
        self.max_distance = max(self.max_distance, math.sqrt(p.x**2 + p.y**2 + p.z**2))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=90.0, help="seconds to listen")
    parser.add_argument("--startup-timeout", type=float, default=180.0)
    args = parser.parse_args()

    rclpy.init()
    node = Monitor()
    start = time.monotonic()
    # Wait for the first pose (Gazebo + rendering can take a while to start).
    while node.counts["/slam/pose"] == 0 and time.monotonic() - start < args.startup_timeout:
        rclpy.spin_once(node, timeout_sec=0.5)
    startup = time.monotonic() - start

    listen_start = time.monotonic()
    while node.counts["/slam/pose"] and time.monotonic() - listen_start < args.duration:
        rclpy.spin_once(node, timeout_sec=0.5)
    listened = time.monotonic() - listen_start

    ok = node.counts["/slam/pose"] > 0 and node.max_distance > 0.0
    print(f"### {'✅' if ok else '❌'} Gazebo sim smoke test\n")
    print(f"First SLAM pose after {startup:.0f}s; then listened for {listened:.0f}s.\n")
    print("| Topic | Messages | Rate |\n|---|---|---|")
    for topic, n in node.counts.items():
        print(f"| `{topic}` | {n} | {n / max(listened + startup, 1e-9):.1f} Hz |")
    print(f"\nMax SLAM distance from start: {node.max_distance:.3f} (map units, up to scale)")
    if not ok:
        print("\nFAIL: " + ("no pose published" if not node.counts["/slam/pose"] else "pose never moved"))

    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
