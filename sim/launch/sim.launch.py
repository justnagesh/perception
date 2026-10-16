"""Launch Gazebo, the ROS <-> Gazebo bridge, the rig driver and the SLAM node.

    ros2 launch sim/launch/sim.launch.py              # with Gazebo GUI
    ros2 launch sim/launch/sim.launch.py headless:=true
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

SIM_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = SIM_DIR.parent
WORLD = str(SIM_DIR / "worlds" / "slam_world.sdf")


def gz_sim(gz_args: str, condition) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
        condition=condition,
    )


def generate_launch_description() -> LaunchDescription:
    headless = LaunchConfiguration("headless")
    drive = LaunchConfiguration("drive")
    use_sim_time = {"use_sim_time": True}

    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("drive", default_value="true", description="auto-drive the rig"),
            gz_sim(f"-r {WORLD}", UnlessCondition(headless)),
            gz_sim(f"-r -s --headless-rendering {WORLD}", IfCondition(headless)),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                parameters=[{"config_file": str(SIM_DIR / "config" / "bridge.yaml")}, use_sim_time],
                output="screen",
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
        ]
    )
