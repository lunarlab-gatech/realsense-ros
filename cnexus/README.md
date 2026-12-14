# cnexus

[![cnexus tests](https://github.com/lunarlab-gatech/realsense-ros/actions/workflows/cnexus.yml/badge.svg)](https://github.com/lunarlab-gatech/realsense-ros/actions/workflows/cnexus.yml)

What [constellation-nexus](https://github.com/lunarlab-gatech/constellation-nexus) needs from this
repository to run its `camera` job. Nothing here is built by colcon (`COLCON_IGNORE`).

- `camera.py` runs one robot's RealSense until stopped, publishing `/<robot>/rgb`, `/<robot>/depth`
  (aligned to color, 16UC1 millimetres) and `/<robot>/camera_info` at 848x480 and 15 fps, or 640x480 on a
  USB 2.0 link. It depends only on this checkout's colcon workspace and the robot's own install, using only
  Python 3.8's standard library. `python3 camera.py --help` lists its options.
- `brightness.py` runs beside the camera and checks one color frame every 10 s, subscribing only while it
  waits for that frame. It prints to the job's output only when the camera's state changes: colour OK,
  overexposed (over half the pixels blown out, all three colours at 250 or more), or no frame arriving.
  The camera keeps running whatever happens to the check.
- `build` builds the colcon workspace holding this checkout (`<workspace>/src/realsense-ros`) on ROS 2 Foxy
  against the robot's system librealsense; constellation-nexus runs it as `cnexus/build [--clean] <old> <new>`
  after moving the checkout to a new commit. ROS ships older librealsense headers that colcon would find first,
  so the system's headers are linked into `build/cnexus_include` and put ahead of them. `--clean` removes only
  this repository's packages' `build/` and `install/` folders.
- `ros_environment.py` is the environment both run ROS in: without conda or `ASAN_OPTIONS`.
- `dds/go2_body_link_cyclonedds.xml` pins CycloneDDS to the Go2's body link, the Orin's internal Ethernet
  to Unitree's body computer.

Tests need neither ROS, colcon nor a camera:

```bash
cd cnexus && python3 -m unittest -v test_brightness test_camera test_build test_ros_environment
```
