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
              --pose---->  /sim/rig_pose          /slam/pose, /slam/path, /slam/map_points
                              |
                              v
                     sim/rig_tf.py --> /tf world -> base_footprint --> TurtleBot3 in RViz
```

Requires ROS 2 Jazzy and Gazebo Harmonic (`ros-jazzy-ros-gz`). From the repo root:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch sim/launch/sim.launch.py               # with Gazebo GUI
ros2 launch sim/launch/sim.launch.py headless:=true
ros2 launch sim/launch/sim.launch.py drive:=false  # drive the rig yourself on /cmd_vel
ros2 launch sim/launch/sim.launch.py rviz:=false   # no RViz
ros2 launch sim/launch/sim.launch.py rviz_config:=turtlebot3   # RViz view following the TurtleBot3
```

### RViz

RViz opens with `sim/rviz/slam.rviz` unless the sim is headless (force it with
`rviz:=true`). It shows, in the Gazebo `world` frame:

- **Camera** — the live `/camera/image_raw` feed SLAM is tracking on
- **SLAM path** (green) — `/slam/path`, the keyframe trajectory
- **SLAM pose** — `/slam/pose`, the current camera pose as axes
- **Map points** — `/slam/map_points`, triangulated landmarks coloured by height
- **TurtleBot3** — a TurtleBot3 model at the rig's ground-truth pose (see below)
- **TF** — `world`, `slam_map` (the camera's optical frame at the start pose) and
  `base_footprint` (the TurtleBot3)

![RViz: camera feed, SLAM path, map points and the TurtleBot3 in the Gazebo sim](docs/images/rviz.png)

The path is up to scale, so its origin and heading match the rig's circle in
the world but not its size. To open RViz against an already running sim:

```bash
rviz2 -d sim/rviz/slam.rviz --ros-args -p use_sim_time:=true
```

#### TurtleBot3

A TurtleBot3 model rides the camera rig, so RViz shows where the robot really is
next to what SLAM estimates. Gazebo publishes the rig's ground-truth pose
(`PosePublisher` on `camera_rig`, bridged to `/sim/rig_pose`); `sim/rig_tf.py`
drops it onto the ground (the rig flies at 0.6 m) and broadcasts
`world -> base_footprint`, and `robot_state_publisher` adds the robot's links from
`turtlebot3_description` (`ros-jazzy-turtlebot3-description`). The robot is only
in RViz; Gazebo still simulates the plain camera rig.

At the overview's zoom the robot is small; `sim/rviz/turtlebot3.rviz` follows it
up close with the camera feed:

```bash
ros2 launch sim/launch/sim.launch.py rviz_config:=turtlebot3
ros2 launch sim/launch/sim.launch.py turtlebot3_model:=waffle   # burger (default), waffle, waffle_pi
```

![RViz: TurtleBot3 Burger following the camera rig's ground-truth pose](docs/images/rviz-turtlebot3.png)

CI captures both screenshots on every run: the `sim-smoke` job runs RViz on a
virtual display (Xvfb) and uploads `rviz.png` and `rviz-turtlebot3.png` in the
`sim-smoke-report` artifact. The smoke test also fails if the TurtleBot3's
`world -> base_footprint` transform is missing or never moves.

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

## C++ core and Gazebo wrapper

`cpp/` is a C++17 port of the same SLAM pipeline, split into two layers:

```
cpp/core     slam_core: the pipeline (ORB, essential matrix, triangulation,
             keyframes, one map scale). Depends only on OpenCV; knows nothing
             about Gazebo or ROS.
cpp/gazebo   gz_slam: wrapper that reaches Gazebo over gz-transport. Starts
             `gz sim`, drives the rig, converts camera frames for the core and
             scores the trajectory against Gazebo's ground-truth poses.
```

Requires CMake 3.16+, OpenCV 4 or 5 and, for the wrapper, Gazebo Harmonic
(gz-transport13, gz-msgs10). The wrapper is skipped if Gazebo isn't found
(`-DSLAM_BUILD_GAZEBO=ON` makes it required).

```bash
cmake -S cpp -B cpp/build
cmake --build cpp/build -j
cpp/build/slam_tests                     # core unit tests
cpp/build/slam_frames --input path/to/frames --fx 718.9 --fy 718.9 --cx 607.2 --cy 185.2
cpp/build/gz_slam --duration 60          # add --headless on a machine with no display
```

`slam_frames` is the C++ version of `python -m slam` and writes the same
`trajectory.txt` / `map_points.txt`. On the same input both produce the same
trajectory. `gz_slam` writes those plus `est_vs_gt.txt` to `output/gz_cpp/`
and prints the scale-aligned trajectory error (ATE).

### MISRA-aligned checks

CI (`cpp-misra` job) gates `cpp/core` and `cpp/gazebo` on three analyzers; any
finding fails the build:

- strict compiler warnings as errors (`-DSLAM_STRICT_WARNINGS=ON`: `-Wconversion`,
  `-Wsign-conversion`, `-Wshadow`, `-Wold-style-cast`, ...)
- clang-tidy with the MISRA-aligned checks in `cpp/.clang-tidy`
- cppcheck (warning, style, performance, portability)

Open-source tools cover only a MISRA-aligned subset; a certified MISRA C++:2023
report needs a licensed checker (Cppcheck Premium, PC-lint Plus, Helix QAC).
To run the same checks locally:

```bash
cmake -S cpp -B cpp/build -DSLAM_STRICT_WARNINGS=ON
cmake --build cpp/build -j
run-clang-tidy -p cpp/build -quiet "cpp/(core|gazebo)/"
cppcheck --enable=warning,style,performance,portability --std=c++17 --language=c++ \
  -I cpp/core/include -I cpp/gazebo --suppress=missingIncludeSystem \
  --suppress=useStlAlgorithm --inline-suppr --error-exitcode=1 cpp/core cpp/gazebo
```

A justified deviation is marked where it occurs, e.g.
`// cppcheck-suppress <id> ; <reason>` or `// NOLINT(<check>): <reason>`.

### Runtime checks

CI also checks both implementations while they run; any report fails the build.

- C++ (`cpp-sanitizers` job): the unit tests and the Gazebo end-to-end run are
  built with AddressSanitizer + LeakSanitizer (out-of-bounds, use-after-free,
  leaks), UndefinedBehaviorSanitizer (signed overflow, bad casts and shifts,
  null dereference) and libstdc++ assertions (bounds-checked containers).
  Leaks inside uninstrumented third-party libraries are suppressed in
  `cpp/lsan.supp`.
- Python (`pytest` job): tests run in dev mode with warnings as errors, NumPy
  divide-by-zero / overflow / NaN results raise (`tests/conftest.py`), and a
  hung test dumps every thread's stack.

To run them locally:

```bash
cmake -S cpp -B cpp/build-asan -DCMAKE_BUILD_TYPE=RelWithDebInfo -DSLAM_SANITIZE=address,undefined
cmake --build cpp/build-asan -j
LSAN_OPTIONS=suppressions=$PWD/cpp/lsan.supp cpp/build-asan/slam_tests

python -X dev -W error -m pytest -o faulthandler_timeout=300
```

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
  config/       ros_gz_bridge topic mappings
  launch/       sim.launch.py: Gazebo + bridge + driver + SLAM node + TurtleBot3 + RViz
  rviz/         slam.rviz: RViz layout for the camera, pose, path, map points and
                TurtleBot3; turtlebot3.rviz: a view following the TurtleBot3
  drive.py      drives the camera rig in a circle via /cmd_vel
  rig_tf.py     broadcasts the TurtleBot3's world -> base_footprint from the rig's pose
  smoke_test.py checks the running sim streams and SLAM tracks (used by CI)
tests/
  test_slam.py  synthetic-data tests for geometry and the pipeline
  test_ros_convert.py  tests for ROS message conversions
docs/
  images/       README screenshots
cpp/
  core/         slam_core library (include/slam, src) and the slam_frames app
  gazebo/       gz_slam: Gazebo wrapper (gz_bridge: gz-transport <-> core)
  tests/        GoogleTest ports of the Python tests
```

## Contributing

1. Create a branch from `main`.
2. Make your changes with clear commit messages.
3. Open a pull request.

## License

_No license chosen yet._
