# perception

Perception and SLAM (Simultaneous Localization and Mapping) experiments.

> **Status:** early stage — the repository is just getting started.

## Overview

This project is a workspace for building and evaluating perception pipelines
and SLAM components, such as:

- Sensor input and calibration (camera, IMU, LiDAR)
- Feature extraction and tracking
- Pose estimation and odometry
- Mapping, loop closure, and optimization

## Getting started

```bash
git clone https://github.com/justnagesh/perception.git
cd perception
```

Requires Python 3.10 or newer.

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

Run the SLAM workflow on a folder of images (sorted by name) or a video file,
passing the camera intrinsics:

```bash
python -m slam --input path/to/frames --fx 718.9 --fy 718.9 --cx 607.2 --cy 185.2
```

Outputs are written to `output/`:

- `trajectory.txt` — `frame_index tx ty tz` camera position per frame
- `map_points.txt` — triangulated 3D map points

Run the tests:

```bash
pytest
```

## Workflow

```
frame -> ORB features -> match to last keyframe -> enough parallax, not pure rotation?
                                                    |-- no  -> reuse keyframe pose
                                                    '-- yes -> essential matrix + recoverPose
                                                               -> triangulate map points
                                                               -> rescale to the map's scale
                                                               -> new keyframe pose
```

This is monocular visual odometry with keyframe mapping. Monocular scale is
unobservable, so the first keyframe step is defined as unit length; each later
step is rescaled so points seen by consecutive keyframe pairs keep the same
depth. The trajectory and map therefore share one scale, which is unknown in
metres and drifts slowly over long runs. Pure rotation is detected with a
homography check and adds no keyframe. When tracking is lost (too few
matches), a warning is logged and frames reuse the last keyframe pose.
There is no relocalization, loop closure or bundle adjustment yet.

## Gazebo simulation (ROS 2)

The `sim/` layer runs the SLAM pipeline on a live camera stream from Gazebo.
Gazebo sensor data is bridged onto ROS 2 topics and consumed by
`slam/ros_node.py`:

```
Gazebo (slam_world.sdf)            ros_gz_bridge               ROS 2
  camera_rig  --camera-->  /camera/image_raw, /camera/camera_info  --> slam node
              --imu----->  /imu                                       |
              <-cmd_vel--  /cmd_vel  <-- sim/drive.py (circle)        v
                                                 /slam/pose, /slam/path, /slam/map_points
  turtlebot3_burger --odom, scan, imu-->  /tb3/odom, /tb3/scan, /tb3/imu, /tf
                    <-cmd_vel---------   /tb3/cmd_vel  <-- sim/drive.py (0.5 m circle)
```

Requires ROS 2 Jazzy and Gazebo Harmonic (`ros-jazzy-ros-gz`). From the repo root:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch sim/launch/sim.launch.py               # with Gazebo GUI
ros2 launch sim/launch/sim.launch.py headless:=true
ros2 launch sim/launch/sim.launch.py drive:=false  # drive the robots yourself
ros2 launch sim/launch/sim.launch.py turtlebot3:=false  # camera rig only
```

### TurtleBot3

A TurtleBot3 Burger from `turtlebot3_gazebo` (`ros-jazzy-turtlebot3-gazebo`) is
spawned at `(0, -0.5)` and drives a 0.5 m circle at 0.15 m/s around the world
origin, inside the box-free centre of the world and out of the camera rig's view,
so it doesn't disturb SLAM. Its gz topics are moved under `/tb3/` (see
`sim/turtlebot3.py`) so its IMU doesn't collide with the rig's `/imu`.
DiffDrive odometry is published on `/tb3/odom` and as `odom -> base_footprint`
on `/tf`; a static `world -> odom` transform places it at the spawn pose.
Drive it yourself with `drive:=false`:

```bash
ros2 topic pub /tb3/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.3}}"
```

On macOS, use the Docker image (headless):

```bash
docker build -f Dockerfile.sim -t perception-sim .
docker run --rm -it perception-sim
```

The SLAM node can also run against any other camera stream:

```bash
python -m slam.ros_node --ros-args -p image_topic:=/my/image -p camera_info_topic:=/my/camera_info
```

Poses are published in the `slam_map` frame — the optical frame of the first
image (z forward), up to scale. In the sim, a static `world -> slam_map`
transform places it at the rig's start pose. `/slam/path` keeps the last
`path_max_length` poses (default 2000). The IMU is bridged but not yet used by SLAM.
The world is generated; edit `sim/worlds/generate_world.py` and regenerate with
`python sim/worlds/generate_world.py > sim/worlds/slam_world.sdf`.

## Project structure

```
slam/
  camera.py     pinhole intrinsics and projection
  features.py   ORB extraction and ratio-test matching
  geometry.py   relative pose estimation and triangulation
  mapping.py    keyframes and map points
  pipeline.py   SlamPipeline: the end-to-end workflow
  __main__.py   command-line entry point
  ros_node.py   ROS 2 node: camera topics in, pose/path/map points out
  ros_convert.py  ROS-free message conversions (image, intrinsics, quaternion)
sim/
  worlds/       Gazebo world (generated) and its generator script
  config/       ros_gz_bridge topic mappings (camera rig, TurtleBot3)
  launch/       sim.launch.py: Gazebo + bridge + drivers + SLAM node + TurtleBot3
  drive.py      drives a robot in a circle via /cmd_vel
  turtlebot3.py TurtleBot3 spawn pose, drive circle and topic namespacing
  smoke_test.py checks the sim streams, SLAM tracks and the TurtleBot3 moves (used by CI)
tests/
  test_slam.py  synthetic-data tests for geometry and the pipeline
  test_ros_convert.py  tests for ROS message conversions
  test_turtlebot3.py   tests for TurtleBot3 topic namespacing
```

## Contributing

1. Create a branch from `main`.
2. Make your changes with clear commit messages.
3. Open a pull request.

## License

_No license chosen yet._
