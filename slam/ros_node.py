"""ROS 2 node that runs the SLAM pipeline on a live camera topic stream.

Subscribes:
    camera_info (sensor_msgs/CameraInfo)  intrinsics; frames are dropped until received
    image       (sensor_msgs/Image)       mono8 / rgb8 / bgr8 / rgba8 / bgra8

Publishes:
    slam/pose        (geometry_msgs/PoseStamped)  current camera-to-world pose
    slam/path        (nav_msgs/Path)              trajectory, last path_max_length poses
    slam/map_points  (sensor_msgs/PointCloud2)    triangulated map points

Poses are expressed in ``map_frame``: the optical frame of the first camera
image (z forward, x right, y down), up to scale.

Example:
    python -m slam.ros_node --ros-args -p image_topic:=/camera/image_raw
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from slam import SlamPipeline
from slam.ros_convert import camera_from_k, image_to_gray, rotation_to_quaternion


class SlamNode(Node):
    def __init__(self):
        super().__init__("slam")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("map_frame", "slam_map")
        self.declare_parameter("min_parallax", 15.0)
        self.declare_parameter("min_matches", 50)
        self.declare_parameter("cloud_every_n_frames", 10)
        self.declare_parameter("path_max_length", 2000)  # 0 = unbounded

        self.map_frame = self.get_parameter("map_frame").value
        self.cloud_every = self.get_parameter("cloud_every_n_frames").value
        if self.cloud_every < 1:
            raise ValueError("cloud_every_n_frames must be >= 1")
        self.path_max_length = self.get_parameter("path_max_length").value
        self.pipeline: SlamPipeline | None = None
        self.path = Path()
        self.path.header.frame_id = self.map_frame

        self.pose_pub = self.create_publisher(PoseStamped, "slam/pose", 10)
        self.path_pub = self.create_publisher(Path, "slam/path", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "slam/map_points", 1)

        self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self._on_camera_info,
            qos_profile_sensor_data,
        )
        # Depth 1: if SLAM falls behind, drop stale frames rather than queue them.
        latest_only = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Image, self.get_parameter("image_topic").value, self._on_image, latest_only
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if self.pipeline is not None:
            return
        camera = camera_from_k(msg.k)
        if camera.fx <= 0 or camera.fy <= 0:
            return
        self.pipeline = SlamPipeline(
            camera,
            min_parallax=self.get_parameter("min_parallax").value,
            min_matches=self.get_parameter("min_matches").value,
        )
        self.get_logger().info(f"Camera intrinsics received: {camera}")

    def _on_image(self, msg: Image) -> None:
        if self.pipeline is None:
            self.get_logger().warn("Waiting for camera_info...", throttle_duration_sec=5.0)
            return
        try:
            gray = image_to_gray(msg.height, msg.width, msg.encoding, msg.step, msg.data)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return

        T = self.pipeline.process(gray)
        header = Header(stamp=msg.header.stamp, frame_id=self.map_frame)
        self._publish_pose(header, T)

        if len(self.pipeline.trajectory) % self.cloud_every == 0:
            points = self.pipeline.map.all_points().astype(np.float32)
            self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))

    def _publish_pose(self, header: Header, T: np.ndarray) -> None:
        pose = PoseStamped(header=header)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, T[:3, 3])
        q = rotation_to_quaternion(T[:3, :3])
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = map(float, q)
        self.pose_pub.publish(pose)

        self.path.header.stamp = header.stamp
        self.path.poses.append(pose)
        if self.path_max_length > 0 and len(self.path.poses) > self.path_max_length:
            del self.path.poses[: -self.path_max_length]
        self.path_pub.publish(self.path)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.pipeline is not None:
            node.get_logger().info(
                f"Processed {len(node.pipeline.trajectory)} frames, "
                f"{len(node.pipeline.map.keyframes)} keyframes, "
                f"{len(node.pipeline.map.all_points())} map points"
            )
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
