"""Launch Gazebo, the ROS <-> Gazebo bridge, the rig driver, the SLAM node and a TurtleBot3.

    ros2 launch sim/launch/sim.launch.py              # with Gazebo GUI
    ros2 launch sim/launch/sim.launch.py headless:=true
    ros2 launch sim/launch/sim.launch.py rviz:=false  # no RViz (default: on unless headless)
    ros2 launch sim/launch/sim.launch.py turtlebot3:=false
"""

import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

SIM_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = SIM_DIR.parent
WORLD = str(SIM_DIR / "worlds" / "slam_world.sdf")
RVIZ_CONFIG = str(SIM_DIR / "rviz" / "slam.rviz")

sys.path.insert(0, str(SIM_DIR))
import turtlebot3 as tb3  # noqa: E402


def gz_sim(gz_args: str, condition) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
        condition=condition,
    )


def turtlebot3_actions(context):
    """Spawn the TurtleBot3 Burger with namespaced topics, bridge it and drive it in a circle."""
    if context.perform_substitution(LaunchConfiguration("turtlebot3")).lower() != "true":
        return []
    # Imported here so turtlebot3:=false works without turtlebot3_gazebo installed.
    from ament_index_python.packages import get_package_share_directory

    models = Path(get_package_share_directory("turtlebot3_gazebo")) / "models"
    sdf = tb3.namespaced_sdf((models / "turtlebot3_burger" / "model.sdf").read_text())
    use_sim_time = {"use_sim_time": True}
    drive_cmd = ["python3", str(SIM_DIR / "drive.py"), "--ros-args", "-p", "use_sim_time:=true"]
    return [
        # turtlebot3_common meshes are referenced as model://turtlebot3_common/...
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(models)),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name", "turtlebot3_burger", "-string", sdf,
                "-x", str(tb3.SPAWN_X), "-y", str(tb3.SPAWN_Y), "-z", str(tb3.SPAWN_Z),
            ],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="turtlebot3_bridge",
            parameters=[{"config_file": str(SIM_DIR / "config" / "turtlebot3_bridge.yaml")}, use_sim_time],
            output="screen",
        ),
        # DiffDrive's odom frame starts at the spawn pose.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="world_to_odom",
            arguments=[
                "--x", str(tb3.SPAWN_X), "--y", str(tb3.SPAWN_Y), "--z", "0",
                "--frame-id", "world", "--child-frame-id", "odom",
            ],
            parameters=[use_sim_time],
        ),
        ExecuteProcess(
            cmd=drive_cmd + [
                "-r", "__node:=drive_tb3", "-r", f"/cmd_vel:=/{tb3.NAMESPACE}/cmd_vel",
                "-p", f"speed:={tb3.SPEED}", "-p", f"radius:={tb3.RADIUS}",
            ],
            condition=IfCondition(LaunchConfiguration("drive")),
            output="screen",
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    headless = LaunchConfiguration("headless")
    drive = LaunchConfiguration("drive")
    rviz = LaunchConfiguration("rviz")
    use_sim_time = {"use_sim_time": True}

    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("drive", default_value="true", description="auto-drive the robots"),
            DeclareLaunchArgument("turtlebot3", default_value="true", description="spawn a TurtleBot3 Burger"),
            DeclareLaunchArgument(
                "rviz",
                default_value=PythonExpression(["'", headless, "' != 'true'"]),
                description="open RViz with sim/rviz/slam.rviz (default: not headless)",
            ),
            # Before gz_sim so GZ_SIM_RESOURCE_PATH is set when Gazebo starts.
            OpaqueFunction(function=turtlebot3_actions),
            gz_sim(f"-r {WORLD}", UnlessCondition(headless)),
            gz_sim(f"-r -s --headless-rendering {WORLD}", IfCondition(headless)),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                parameters=[{"config_file": str(SIM_DIR / "config" / "bridge.yaml")}, use_sim_time],
                output="screen",
            ),
            # slam_map is the camera's optical frame (z forward, x right, y down)
            # at the rig's start pose: (0, -RADIUS, 0.6) plus the 0.1 m camera
            # offset, see sim/worlds/generate_world.py. SLAM is up to scale, so
            # only the origin and orientation line up with the world.
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=[
                    "--x", "0.1", "--y", "-5.0", "--z", "0.6",
                    "--qx", "-0.5", "--qy", "0.5", "--qz", "-0.5", "--qw", "0.5",
                    "--frame-id", "world", "--child-frame-id", "slam_map",
                ],
                parameters=[use_sim_time],
            ),
            ExecuteProcess(
                cmd=["python3", str(SIM_DIR / "drive.py"), "--ros-args", "-p", "use_sim_time:=true"],
                condition=IfCondition(drive),
                output="screen",
            ),
            ExecuteProcess(
                cmd=["python3", "-m", "slam.ros_node", "--ros-args", "-p", "use_sim_time:=true"],
                cwd=str(REPO_ROOT),
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", RVIZ_CONFIG],
                parameters=[use_sim_time],
                condition=IfCondition(rviz),
            ),
        ]
    )
