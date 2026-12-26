# percept_doctor

[![CI](https://github.com/darshmenon/percept_doctor/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/darshmenon/percept_doctor/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/license-Apache--2.0-green)](LICENSE)

**Use it when** your robot's camera or depth sensor is not working, or whatever uses the images gets nothing useful.

**What it does:** checks ROS 2 image, depth and point cloud (3D points) streams and tells you if they are missing, frozen, too dark or empty. It only reads. It checks 2D laser scans (`LaserScan`) only when you pass `--scan`.

**What you get back:** findings with a code and, with `--hints`, a next step:

```
ERROR [IMAGE_FROZEN] /cam/image_raw delivers identical frames (10+ in a row): the camera driver is stuck
      -> restart the camera driver; a stuck pipeline keeps republishing the last frame
```

**First command,** with your sensors running (after [Install](#install)):

```bash
percept_doctor --once 10 --hints       # watch 10 s, print one report, exit 1 on any ERROR
```

Companion to [nav2_doctor](https://github.com/darshmenon/nav2_doctor) (why isn't my robot moving?), [armdoc](https://github.com/darshmenon/armdoc) (why isn't my arm moving?) and [slam_doctor](https://github.com/darshmenon/slam_doctor) (is my SLAM healthy?).

## Install

Install from PyPI. It needs a sourced ROS 2 environment (CI builds it on Humble, Jazzy and Lyrical).

```bash
source /opt/ros/humble/setup.bash               # use your distro
/usr/bin/python3 -m venv --system-site-packages ~/doctor-venv && source ~/doctor-venv/bin/activate   # the Python your ROS uses
pip install percept_doctor
```

Or with colcon:

```bash
cd ~/ros2_ws/src && git clone https://github.com/darshmenon/percept_doctor.git
cd .. && colcon build --packages-select percept_doctor && source install/setup.bash
```

## Quick start

A pip install gives you the `percept_doctor` command; the `ros2 run` form below needs the colcon build.

```bash
ros2 run percept_doctor percept_doctor                  # live, a report every 2 s
ros2 run percept_doctor percept_doctor --hints          # with a suggested next step per finding
ros2 run percept_doctor percept_doctor --once 10        # watch 10 s, print one report, exit 1 if any ERROR (for CI)
ros2 run percept_doctor percept_doctor --ns /camera     # only topics under one namespace
```

Sensor topics are found by message type (`sensor_msgs/Image`, `PointCloud2`), up to 8 at a time, so it needs no configuration. Compressed and theora variants are skipped.

## What it checks

| Code | Level | Means |
|---|---|---|
| `NO_SENSORS` | warn | no image, depth or point cloud topic on the graph (wrong domain or namespace, driver not running) |
| `STREAM_NONE` | error | a sensor topic is advertised but no message ever arrived (driver up but silent, or a QoS mismatch) |
| `STREAM_STALE` | error | a stream went silent for more than 2 s |
| `LOW_RATE` | warn | a live stream runs below 5 Hz |
| `FRAME_GAP` | warn | more than 5% of frames (and at least two) are missing, judged from gaps in the header stamps; dropped by the driver or lost in transport. Unit-tested, not yet run on a live camera |
| `STREAM_LAG` | warn | messages arrive more than 0.5 s after their header stamp (ignored under sim time) |
| `IMAGE_DARK` / `IMAGE_FLAT` / `IMAGE_SATURATED` | warn | very dark, no contrast (covered lens or blank), or blown out |
| `IMAGE_FROZEN` | error | ten or more identical frames with an identical stamp, **or** identical frames while the stamps keep advancing on a real clock: the pixels are frozen but the driver keeps stamping (seen on ZED X). Real sensors always have noise |
| `IMAGE_STATIC` | warn | identical frames while the stamps advance, **only when a simulator drives time** (`/clock` is live or stamps are sim time): normal for a still scene on a noiseless simulated camera |
| `DEPTH_POOR` / `DEPTH_DEAD` | warn / error | under 20% or under 1% of depth pixels are valid |
| `CLOUD_EMPTY` | error | the point cloud has zero points |
| `NO_CAMERA_INFO` | warn | image streams are live but no `camera_info` exists |

Thresholds are the defaults in `Config` (`core.py`); `--grace`, `--stale` and `--min-rate` change the common ones.

## Per-robot baselines

A camera that is healthy at 15 Hz on one robot may be struggling at 15 Hz on another. Record normal once, then get warned on drift:

```bash
percept_doctor --learn 60 --baseline-file my_robot.json     # on healthy sensors: writes each stream's normal rate (waits up to 15 s more for late streams)
percept_doctor --baseline --baseline-file my_robot.json     # later: RATE_DROP / RATE_SPIKE below half or above double normal
```

The rate is the median messages per second: plain statistics, no model. A silent stream is still `STREAM_STALE`, not a rate finding.

## Limits

- Image statistics come from a small subsample (about 48 x 64 pixels), so it is cheap, but it cannot see a small defect.
- Supported encodings: `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8`, `mono16`, `16UC1`, `32FC1`. Others (Bayer, YUV) are counted for rate and staleness only.
- 2D laser scans (`LaserScan`) are checked only with `--scan` (rate and staleness like other streams, `SCAN_NO_RETURNS` when almost no beam has a return, `SCAN_FROZEN` for identical ranges in a row); the check logic is unit-tested, the ROS subscription for it has not been run on a live graph. [nav2_doctor](https://github.com/darshmenon/nav2_doctor) reports a missing or silent scan.
- It does not check calibration quality, focus, or whether a detector finds anything.
- `PointCloud2` is checked for rate, lag and emptiness, not for point quality.

## Status

`test/` has 49 tests: 38 run without ROS, and 11 end-to-end tests need a sourced ROS 2 environment. Hands-on runs, as of 0.1.0:

- **Fake camera:** healthy, dark, frozen, no `camera_info`, silent each gave the expected finding.
- **UR3 Gazebo sim** (head and wrist cameras, depth, point clouds, 7 streams): reads healthy. Pausing the sim made all 7 streams `STREAM_STALE` with a growing silence time, and they returned to healthy after the resume.
- That run found a false positive: noiseless simulated cameras on a still scene deliver bit-identical frames (81 frames, 1 distinct image) with advancing stamps. A first fix downgraded it everywhere, which would have missed a real freeze (a [ZED X report](https://community.stereolabs.com/t/zed-x-camera-publishes-frozen-stale-image-frames-indefinitely-requires-node-restart-to-recover/11118) shows stamps and `camera_info` advancing while the pixels repeat). The check now tells sim from real: identical frames are `IMAGE_STATIC` (warn) only when `/clock` is live or stamps are sim time, and `IMAGE_FROZEN` (error) on a real clock. Verified with a fake camera in both modes (`test/fake_camera.py --frozen` and `--frozen --sim`) and the real webcam stays quiet.

- **Real webcam** (a laptop USB camera bridged with `test/webcam_bridge.py`, about 26 Hz): reads healthy over 581 frames, with no false `IMAGE_STATIC` or `IMAGE_FROZEN`, which confirms real sensor noise keeps those checks quiet. A covered or dark lens was not tried.

Not tested: a depth sensor or RealSense on hardware, and ROS 2 Jazzy or Lyrical locally (CI builds them). Run it on your own sensors and report what it gets wrong.

CI builds it on ROS 2 Humble, Jazzy and Lyrical. Build: `colcon build --packages-select percept_doctor`. Tests: `python3 -m pytest test` (the ROS tests are skipped without ROS). Try it without a robot: `python3 test/fake_camera.py [--dark|--frozen|--no-info|--stop-after N|--sim]`, or on a real webcam: `python3 test/webcam_bridge.py --seconds 30` (publishes `/cam/image_raw`, writes nothing to disk).

## Tested on

Only what was actually run (dates are when):
- 2026-12-19: the unit tests (`python3 -m pytest -q`), 31 pass, 1 skipped, Python 3.10 on Ubuntu 22.04, no ROS simulation. Results described elsewhere in this README were produced by the author earlier and were not rerun on this date.

## Works well with

| Repo | How |
|---|---|
| [vslam_preflight](https://github.com/darshmenon/vslam_preflight) | visual SLAM needs good images |
| [marker-servo](https://github.com/darshmenon/marker-servo) | needs a working camera |
| [rosnav](https://github.com/darshmenon/rosnav) | depth and cloud for Nav2 |
| [ros2_doctor_mcp](https://github.com/darshmenon/ros2_doctor_mcp) | uses or checks this repo |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
