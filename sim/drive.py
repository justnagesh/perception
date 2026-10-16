"""Drive a simulated robot around a circle by publishing /cmd_vel.

The defaults drive the camera rig: the radius matches RADIUS in
sim/worlds/generate_world.py so the rig stays in the obstacle-free band.
The launch file reuses it for the TurtleBot3 by remapping /cmd_vel and
setting speed/radius from sim/turtlebot3.py.
"""

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Driver(Node):
    def __init__(self):
        super().__init__("drive")
        self.declare_parameter("speed", 0.5)  # m/s
        self.declare_parameter("radius", 5.0)  # m
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(0.1, self._tick)

    def _tick(self) -> None:
        speed = self.get_parameter("speed").value
        msg = Twist()
        msg.linear.x = speed
        msg.angular.z = speed / self.get_parameter("radius").value
        self.pub.publish(msg)


def main() -> None:
    # Handle SIGINT ourselves: rclpy's handler would shut the context down
    # before the stop command below could be published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())  # stop the rig
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
