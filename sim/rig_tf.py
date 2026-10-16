"""Broadcast world -> base_footprint so a TurtleBot3 model follows the rig in RViz.

Gazebo's PosePublisher on camera_rig (sim/worlds/generate_world.py) streams the
rig's ground-truth world pose, bridged to /sim/rig_pose. The rig flies at 0.6 m,
so the pose is dropped onto the ground plane (x, y and yaw only) and published
as the TurtleBot3's base_footprint; robot_state_publisher adds the rest of the
robot's frames.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


def planar(transform: TransformStamped, frame_id: str, child_frame_id: str) -> TransformStamped:
    """Project a transform onto the ground plane: keep x, y and yaw."""
    q = transform.transform.rotation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    out = TransformStamped()
    out.header.stamp = transform.header.stamp
    out.header.frame_id = frame_id
    out.child_frame_id = child_frame_id
    out.transform.translation.x = transform.transform.translation.x
    out.transform.translation.y = transform.transform.translation.y
    out.transform.rotation.z = math.sin(yaw / 2.0)
    out.transform.rotation.w = math.cos(yaw / 2.0)
    return out


class RigTf(Node):
    def __init__(self):
        super().__init__("rig_tf")
        self.declare_parameter("model", "camera_rig")
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("child_frame_id", "base_footprint")
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(TFMessage, "/sim/rig_pose", self._on_poses, 10)

    def _on_poses(self, msg: TFMessage) -> None:
        model = self.get_parameter("model").value
        for t in msg.transforms:
            # Gazebo scopes names with "::" (the bridge turns them into "/").
            if t.child_frame_id.replace("::", "/").split("/")[-1] != model:
                continue
            out = planar(
                t,
                self.get_parameter("frame_id").value,
                self.get_parameter("child_frame_id").value,
            )
            if out.header.stamp.sec == 0 and out.header.stamp.nanosec == 0:
                out.header.stamp = self.get_clock().now().to_msg()
            self.broadcaster.sendTransform(out)
            return
        frames = [t.child_frame_id for t in msg.transforms]
        self.get_logger().warn(f"no pose for {model!r} in {frames}", throttle_duration_sec=10.0)


def main() -> None:
    rclpy.init()
    node = RigTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
