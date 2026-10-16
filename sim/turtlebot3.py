"""TurtleBot3 Burger for the sim: spawn pose, drive circle and topic namespacing.

The stock turtlebot3_gazebo model publishes on root gz topics (imu, scan,
cmd_vel, odom, /tf); its imu would collide with the camera rig's. namespaced_sdf
moves every topic under NAMESPACE so both robots can share the world.

The burger drives a RADIUS circle around the world origin, inside the box-free
disc (the nearest box edge is ~0.9 m out, see sim/worlds/generate_world.py)
and outside the camera rig's field of view.
"""

import re

NAMESPACE = "tb3"
RADIUS = 0.5  # drive circle radius (m)
SPEED = 0.15  # m/s, burger max is 0.22
# Starting at (0, -RADIUS) heading +x, a left turn of SPEED/RADIUS circles the origin.
SPAWN_X, SPAWN_Y, SPAWN_Z = 0.0, -RADIUS, 0.01

_TOPIC = re.compile(r"<(topic|odom_topic|tf_topic)>\s*/?([^<\s]+)\s*</\1>")


def namespaced_sdf(sdf: str, namespace: str = NAMESPACE) -> str:
    """Prefix every gz topic in a model SDF with /namespace."""
    return _TOPIC.sub(lambda m: f"<{m[1]}>/{namespace}/{m[2]}</{m[1]}>", sdf)
