# Changelog

All notable changes to Lipix_Calibration (fork of [hku-mars/LiDAR_IMU_Init](https://github.com/hku-mars/LiDAR_IMU_Init))
are recorded here. Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
Full technical detail for each entry: [ROS2_PORT_DETAILS.md](ROS2_PORT_DETAILS.md).

## [Unreleased] — branch `lipix/jazzy-port`

Base: upstream `66b157a` ("Fix Robosense support (#139)"), the latest upstream commit (2026-04-30).

### Status

| Item | State |
|---|---|
| Builds on ROS 2 Jazzy / Ubuntu 24.04 | Done (verified on the Lipix PC) |
| Node starts with every config, clean shutdown | Done (verified) |
| End-to-end run on synthetic Mid-360s data | Done (verified, see details) |
| Livox Mid-360s config and launch files | Done |
| Install and calibration guide for real hardware | Done ([INSTALL_ROS2_MID360S.md](INSTALL_ROS2_MID360S.md)) |
| Calibration on the real Mid-360s | **Open** (next step, by the team) |
| Time-offset estimate accuracy | **Open** (see Known issues) |
| Docker image build | **Open** (Dockerfile updated, not built) |
| ROS 1 bag conversion for the sample datasets | **Open** (documented, not tested) |
| Committed | Done (on `lipix/jazzy-port`, not pushed) |

### Added

- ROS 2 Jazzy support: ament_cmake build, `package.xml` format 3, rclcpp node `laser_mapping`.
- `config/mid360s.yaml`: Livox Mid-360s with its built-in IMU (`/livox/imu`, `mean_acc_norm: 1.0`,
  `gyr_cov: 50`), based on upstream Mid-360 guidance (issues #77, #90, #93, #100).
- `launch/livox_mid360s.launch.py`: LI-Init + RViz2 for a running driver or a bag.
- `launch/livox_mid360s_driver.launch.py`: starts livox_ros_driver2 (CustomMsg, 10 Hz) + LI-Init + RViz2
  for live calibration. Arguments: `driver_config`, `config_file`, `frame_id`, `rviz`, `rviz_cfg`.
- Python launch files for every LiDAR type (`*.launch.py`), with `config_file`, `rviz`, `rviz_cfg`, `use_sim_time`.
- `documents/INSTALL_ROS2_MID360S.md`: install, network, calibration procedure and SLAM hand-off guide.
- Lenient parameter loading: integer YAML values are accepted for floating-point parameters.
- Shutdown on SIGTERM as well as SIGINT; the PCD file and results are written after the loop stops.

### Changed

- Livox input: `livox_ros_driver/CustomMsg` → `livox_ros_driver2/msg/CustomMsg`.
- Ceres: `QuaternionParameterization` (removed in Ceres 2.2) → `QuaternionManifold`. Ceres 2.0 still compiles.
- C++14 → C++17 (needed by rclcpp and Ceres 2.2).
- TF: `tf` → `tf2_ros`. Logging: `ROS_*` → `RCLCPP_*`. Boost filesystem → `std::filesystem`.
- Python embedding for result plots: `PythonLibs` → `find_package(Python3 ... NumPy)`.
- Config files: ROS 2 parameter format (`/**: ros__parameters:`); values that the ROS 1 launch files set
  (`point_filter_num`, `max_iteration`, `cube_side_length`) moved into the YAML.
- RViz configs converted to RViz2 (same displays, topics and fixed frame `camera_init`).
- Subscriptions use best-effort QoS (compatible with drivers and `ros2 bag play`), bounded queues.
- `msg/States.msg`: `Header` → `std_msgs/Header`.
- Dockerfile: `ros:melodic` → `ros:jazzy`, with Livox-SDK2 and livox_ros_driver2.
- README: ROS 2 prerequisites, build and run instructions.
- `documents/`: changelog, detailed port record, Mid-360s install guide.

### Removed

- ROS 1 XML launch files (`launch/*.launch`), replaced by `*.launch.py`.
- Unused `/livox/imu/async` publisher and the unused `Preprocess::pub_func`.

### Unchanged

- The algorithm: odometry, initialization, optimization and refinement code paths are the same.
- Topic names (`/cloud_registered`, `/aft_mapped_to_init`, `/path`, ...), frames (`camera_init`, `aft_mapped`).
- Output files: `result/Initialization_result.txt`, `Log/`, `PCD/` in the source directory.

### Known issues

- **Time offset under-estimated in simulation.** With a known 20 ms IMU delay, the reported lag was
  7.4 ms in two runs with different excitation. Rotation, translation and gravity were recovered
  correctly. It is not yet known whether this bias also exists in upstream ROS 1, or comes from the
  synthetic data. The check with zero true offset was stopped before it finished.
- The result plot window blocks processing until it is closed (upstream behaviour).
- `libceres-dev` is not installed system-wide on the Lipix PC (needs `sudo apt install libceres-dev`).
- The Lipix PC's Wi-Fi is on the same subnet as the Mid-360s (192.168.1.0/24). The install guide
  describes the route fix.

### Context

- Upstream has no ROS 2 version. Community ports exist, none endorsed by the maintainers:
  closed PR #135, morte2025's port (issue #120), `cheny110/calib_ws` (issue #111).
- A central-agent handoff (2026-12-12) listed three findings for morte2025/LiDAR_IMU_Init_ROS2 (f8bfd9d):
  C++14 vs Ceres 2.2, the Ceres `LocalParameterization` calls, and a wrong package name in a launch file.
  All three are addressed in this port.
