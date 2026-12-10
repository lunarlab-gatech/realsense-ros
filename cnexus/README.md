# cnexus

[![cnexus tests](https://github.com/lunarlab-gatech/realsense-ros/actions/workflows/cnexus.yml/badge.svg)](https://github.com/lunarlab-gatech/realsense-ros/actions/workflows/cnexus.yml)

What [constellation-nexus](https://github.com/lunarlab-gatech/constellation-nexus) needs from this
repository to run its `camera` job. Nothing here is built by colcon (`COLCON_IGNORE`).

- `camera.py` runs one robot's RealSense until stopped, publishing `/<robot>/rgb`, `/<robot>/depth`
  (aligned to color, 16UC1 millimetres) and `/<robot>/camera_info` at 848x480 and 15 fps, or 640x480 on a
  USB 2.0 link. It depends only on this checkout's colcon workspace and the robot's own install, using only
  Python 3.8's standard library. `python3 camera.py --help` lists its options.
- `dds/go2_body_link_cyclonedds.xml` pins CycloneDDS to the Go2's body link, the Orin's internal Ethernet
  to Unitree's body computer.

Tests need neither ROS nor a camera:

```bash
cd cnexus && python3 -m unittest -v test_camera
```
