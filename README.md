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
frame -> ORB features -> match to last keyframe -> enough parallax?
                                                    |-- no  -> reuse keyframe pose
                                                    '-- yes -> essential matrix + recoverPose
                                                               -> new keyframe pose
                                                               -> triangulate map points
```

This is monocular visual odometry with keyframe mapping: each keyframe step
has unit-length translation, so the trajectory is correct only up to scale.
There is no loop closure or bundle adjustment yet.

## Project structure

```
slam/
  camera.py     pinhole intrinsics and projection
  features.py   ORB extraction and ratio-test matching
  geometry.py   relative pose estimation and triangulation
  mapping.py    keyframes and map points
  pipeline.py   SlamPipeline: the end-to-end workflow
  __main__.py   command-line entry point
tests/
  test_slam.py  synthetic-data tests for geometry and the pipeline
```

## Contributing

1. Create a branch from `main`.
2. Make your changes with clear commit messages.
3. Open a pull request.

## License

_No license chosen yet._
