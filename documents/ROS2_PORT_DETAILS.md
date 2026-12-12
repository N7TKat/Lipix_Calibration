# LI-Init ROS 2 Jazzy port: detailed record

Branch `lipix/jazzy-port`, based on upstream commit `66b157a` of
[hku-mars/LiDAR_IMU_Init](https://github.com/hku-mars/LiDAR_IMU_Init). Work done on 2026-12-12.
Summary of changes: [CHANGELOG.md](CHANGELOG.md). Hardware setup: [INSTALL_ROS2_MID360S.md](INSTALL_ROS2_MID360S.md).

## 1. Starting point

### 1.1 What LI-Init is

LI-Init calibrates a LiDAR against an IMU without targets. It estimates the extrinsic (rotation and
translation from LiDAR to IMU), the time offset between the two clocks, the IMU biases and gravity.
It runs a LiDAR-only odometry (FAST-LO, derived from FAST-LIO2) and collects LiDAR and IMU motion
until there is enough excitation. It then solves for the calibration with Ceres, switches to
LiDAR–inertial odometry and refines the extrinsic online.

### 1.2 The repository before the port

- ROS 1 only: catkin, `roscpp`, `tf`, `eigen_conversions`, `livox_ros_driver` (v1), XML launch files,
  `rosparam` YAML.
- One executable, `li_init`, from four translation units: `src/laserMapping.cpp` (node and main loop),
  `src/preprocess.cpp` (per-LiDAR point parsing), `include/LI_init/LI_init.cpp` (initialization and
  Ceres solves), and `include/ikd-Tree/ikd_Tree.cpp` (incremental k-d tree).
- Tested by upstream with Ceres 2.0, which still had `LocalParameterization`.
- About 230 lines touched ROS APIs, mostly in `laserMapping.cpp`.

### 1.3 Upstream research

| Finding | Source |
|---|---|
| No official ROS 2 version. A ROS 2 PR was closed unmerged the same day. | PR #135 |
| Community ports exist: morte2025 (no URL in the thread), `cheny110/calib_ws`. None endorsed or answered by the maintainers. | issues #120, #111 |
| Mid-360 works through livox_ros_driver2 with CustomMsg; "you don't need to change anything of this repo" (ROS 1). | issue #84 |
| Built-in Livox IMU reports acceleration in g: `mean_acc_norm: 1`. | issues #93, #77 |
| Large `gyr_cov` is needed, otherwise EKF lag biases the time offset. Lower it if the map layers. | issue #93 |
| The code assumes 10 Hz input and cuts it into sub-frames; a 50 Hz driver makes odometry diverge. | issue #100 |
| Raise `data_accum_length` to 1000–1500 if initialization finishes too fast. | issue #77 |
| Run-to-run spread of about 1° / 2 cm is normal; average several runs. | issue #90 |
| A user reports a Mid-360 translation about 6x off the CAD value; no cause given. | issue #133 |

### 1.4 Central-agent handoff

The handoff of 2026-12-12 named three problems in `morte2025/LiDAR_IMU_Init_ROS2` (f8bfd9d). That
repository is not cloned on this machine. The same three points apply to this code base and are
handled here:

| Handoff finding | In this port |
|---|---|
| CMake forces C++14; Ceres 2.2 needs C++17 | `CMAKE_CXX_STANDARD 17` |
| Ceres calls to replace (their `LI_init.cpp` lines 325, 361, 424) | Same three calls (lines 324, 360, 423 here) now use `QuaternionManifold` |
| `livox_mid360.launch.py` names package `lidar_imu_init2` | All launch files use `lidar_imu_init` |

### 1.5 Environment on the Lipix PC

| Component | State |
|---|---|
| OS / ROS | Ubuntu 24.04.5, ROS 2 Jazzy |
| Compiler / CMake | GCC 13.3, CMake 3.28 |
| PCL / Eigen / Python | PCL 1.14, Eigen 3.4, Python 3.12, NumPy 1.26, matplotlib 3.6 |
| Ceres | **Not installed** (`libceres-dev` 2.2.0 available from apt; sudo needs a password) |
| Livox | Livox-SDK2 in `/usr/local`; livox_ros_driver2 in `~/ws_livox`, commit 13eb05e ("support Mid-360s Lidar, Ubuntu 24.04 and ROS2 Jazzy") |
| Network | Ethernet `enp4s0` (down); Wi-Fi `wlo1` on 192.168.1.42/24, the same subnet as the LiDAR |
| Reference port | `~/lidar_ws/src/FAST_LIO_ROS2` (patterns used as reference); `~/Lipix_SLAM` consumes the calibration |

## 2. Design decisions

| Decision | Why |
|---|---|
| Keep the original single-threaded main loop; replace `ros::spinOnce()` with `SingleThreadedExecutor::spin_some()` in the same loop | Smallest behavioural change. The loop body (EKF, map update, initialization) keeps its local state, so no refactor of ~350 lines into a class was needed. Callbacks run on the same thread as before. |
| `rclcpp::WallRate(5000)` | The ROS 1 loop slept on wall time; this keeps pacing independent of `use_sim_time`. |
| Algorithm time stays in `double` seconds; two helpers, `get_time_sec()` and `make_stamp()`, convert at the message boundary | Same arithmetic as ROS 1 `toSec()` / `fromSec()`, with nanosecond rounding and carry handling. Negative and epoch-scale times are handled. |
| Livox via `livox_ros_driver2` as a hard dependency | Same as upstream (v1 was required). The Mid-360s needs driver2 anyway. |
| Messages `Pose6D` and `States` stay in the package, generated with rosidl | Keeps the interface; `Pose6D` is used in the IMU propagation. `rosidl_get_typesupport_target` links them into the executable. |
| Ceres helper `MakeQuaternionParameterization()` with a version check | Ceres 2.2 removed `LocalParameterization`. Both variants use (w, x, y, z) order, so the solve is unchanged. Ceres 2.0 still compiles. |
| Lenient parameter reader `read_param()` (dynamic typing, int → double) | ROS 2 rejects `gyr_cov: 2` for a double parameter with an exception. Every upstream config has such values, and users write them naturally. |
| Parameter names: `common/lid_topic` → `common.lid_topic` | ROS 2 nested parameter naming. YAML keys stay the same, wrapped in `/**: ros__parameters:` so any node name matches. |
| Launch-file `<param>` values moved into the YAML | One source of truth; `ros2 run` with only the YAML gives the same result as the launch file. |
| Best-effort subscriptions, depth 1000 (LiDAR) and 20000 (IMU) | Best-effort receives from both reliable and best-effort publishers (drivers, `ros2 bag play`). ROS 1 used 200000; DDS history is a real buffer, so it is bounded. 20000 IMU messages cover ~100 s at 200 Hz, which also bridges the pause while the result plot is open. |
| Publishers: default reliable QoS, depth 100 | RViz2 default subscriptions are reliable. |
| Own SIGINT/SIGTERM handler (`SignalHandlerOptions::None`); the handler only sets an atomic flag | The original wrote the PCD inside the signal handler. Now the loop exits, then main writes the PCD, prints the result and calls `rclcpp::shutdown()`. SIGTERM matters because `ros2 launch` escalates to it. |
| Output paths stay at the source directory (`ROOT_DIR`) | Same behaviour and file locations as before. The "result written to" message now prints the real path instead of `ros::package::getPath`. |
| `std::filesystem` instead of `boost::filesystem` | Removes a transitive Boost dependency that ROS 1 headers used to provide. |
| Removed the never-used `/livox/imu/async` publisher and `Preprocess::pub_func` | Dead code: neither ever published a message. |
| Node name `laser_mapping` | ROS 2 naming convention, as in FAST_LIO_ROS2. Topics and frames unchanged. |

## 3. File-by-file changes

### Build

- **`CMakeLists.txt`**: rewritten for ament_cmake. CMake ≥ 3.14, C++17, Release `-O3`; OpenMP and
  multi-core flags kept. `find_package` for rclcpp, msgs, tf2, tf2_ros, pcl_conversions, livox_ros_driver2,
  Eigen3, PCL (common io filters kdtree), Ceres, and Python3 (Interpreter Development NumPy).
  Removed the duplicate `-std=c++14 ... -std=c++0x` flags and the hard-coded `../../devel/include`.
  Installs the executable to `lib/lidar_imu_init` and `launch/`, `config/`, `rviz_cfg/` to `share/`.
- **`package.xml`**: format 3, `ament_cmake`, `rosidl_default_generators`, `member_of_group
  rosidl_interface_packages`. rosdep keys for `libceres-dev`, `libpcl-dev`, `eigen`, python3 packages.
  Exec dependencies for launch, launch_ros, rviz2.

### Messages

- **`msg/States.msg`**: `Header header` → `std_msgs/Header header` (ROS 2 does not resolve a bare `Header`).
- **`msg/Pose6D.msg`**: unchanged content; trailing newline added. Generated header `lidar_imu_init/msg/pose6_d.hpp`.

### Source

- **`include/common_lib.h`**: ROS 2 headers; `Pose6D` typedef → `lidar_imu_init::msg::Pose6D`;
  `MeasureGroup::imu` holds `sensor_msgs::msg::Imu::ConstSharedPtr`. New helpers: `li_logger()`
  (logger for code without a node), `get_time_sec()`, `make_stamp()`. Removed `tf` and `eigen_conversions`
  includes; neither was used.
- **`src/laserMapping.cpp`**
  - Includes: rclcpp, `nav_msgs/msg/*`, `geometry_msgs/msg/*`, `tf2/LinearMath/Quaternion.h`,
    `tf2_ros/transform_broadcaster.h`, `livox_ros_driver2/msg/custom_msg.hpp`, `<filesystem>`, `<atomic>`.
  - Callbacks take `ConstSharedPtr`. `imu_cbk` no longer takes the unused publisher argument.
    The IMU copy uses `std::make_shared`.
  - Publish functions take `rclcpp::Publisher<...>::SharedPtr`. `publish_odometry` sends a
    `geometry_msgs::msg::TransformStamped` through `tf2_ros::TransformBroadcaster`
    (`camera_init` → `aft_mapped`, as before).
  - `tf::createQuaternionMsgFromRollPitchYaw` → `quaternion_from_rpy()` (tf2 `setRPY`, same convention).
  - `main()`: `rclcpp::init` without signal handlers, `read_param()` for all 33 parameters, a check that
    `Rot_LI_cov` / `Trans_LI_cov` have 3 values (ROS 1 indexed an empty vector if they were missing),
    publishers and subscriptions, executor, `spin_some()` in the loop. After the loop: PCD save,
    result print, `rclcpp::shutdown()`.
  - `flg_exit` is `std::atomic<bool>`.
- **`src/preprocess.h/.cpp`**: driver2 and `sensor_msgs::msg::PointCloud2` types; `toSec()` →
  `get_time_sec()`. The per-LiDAR point structs (Velodyne, Ouster, Hesai, RoboSense) are unchanged.
- **`src/IMU_Processing.hpp`**: ROS 2 headers and types; `ROS_WARN/INFO` → `RCLCPP_*`; `ROS_ASSERT` →
  an exception (ROS 1 asserts were active in Release; `assert` would not be).
- **`include/LI_init/LI_init.h/.cpp`**: driver-independent; IMU type → ROS 2. Ceres helper (see section 2);
  `<cfloat>` for `DBL_MAX` (it used to come in through ROS 1 headers); `<ceres/version.h>`.

### Parameter reference (node `laser_mapping`)

| Parameter | Type | Default | Note |
|---|---|---|---|
| `common.lid_topic` / `common.imu_topic` | string | `/livox/lidar` / `/livox/imu` | |
| `preprocess.lidar_type` | int | 1 | 1 Livox, 2 Velodyne, 3 Ouster, 4 L515, 5 Hesai, 6 RoboSense |
| `preprocess.scan_line`, `preprocess.blind`, `preprocess.feature_extract_en` | int / double / bool | 16 / 1.0 / false | |
| `initialization.cut_frame`, `.cut_frame_num`, `.orig_odom_freq` | bool / int / int | true / 1 / 10 | |
| `initialization.online_refine_time`, `.mean_acc_norm`, `.data_accum_length` | double | 20 / 9.81 / 300 | |
| `initialization.Rot_LI_cov`, `.Trans_LI_cov` | double[3] | 5e-5 ×3 / 5e-4 ×3 | must have 3 values |
| `mapping.filter_size_surf`, `.filter_size_map`, `.det_range` | double | 0.5 / 0.5 / 300 | |
| `mapping.gyr_cov`, `.acc_cov`, `.grav_cov`, `.b_gyr_cov`, `.b_acc_cov` | double | 0.1 / 0.1 / 0.001 / 1e-4 / 1e-4 | |
| `publish.path_en`, `.scan_publish_en`, `.dense_publish_en`, `.scan_bodyframe_pub_en` | bool | true | |
| `pcd_save.pcd_save_en`, `pcd_save.interval` | bool / int | false / -1 | |
| `point_filter_num`, `max_iteration`, `cube_side_length` | int / int / double | 2 / 4 / 200 | were launch `<param>`s in ROS 1 |
| `map_file_path`, `runtime_pos_log_enable` | string / bool | "" / false | kept from upstream, not used by the loop |

Integer YAML values are accepted for every floating-point parameter.

### Topics and frames (unchanged names)

| Direction | Topic | Type |
|---|---|---|
| in | `common.lid_topic` | `livox_ros_driver2/msg/CustomMsg` (lidar_type 1) or `sensor_msgs/msg/PointCloud2` |
| in | `common.imu_topic` | `sensor_msgs/msg/Imu` |
| out | `/cloud_registered`, `/cloud_registered_body`, `/cloud_effected`, `/Laser_map` | `sensor_msgs/msg/PointCloud2` |
| out | `/aft_mapped_to_init` | `nav_msgs/msg/Odometry` |
| out | `/path` | `nav_msgs/msg/Path` |
| out | `/tf` | `camera_init` → `aft_mapped` |

### Configuration, launch, visualisation, packaging

- **`config/*.yaml`** (7 files): wrapped in `/**: ros__parameters:`; content unchanged; the launch-file
  values were appended (`point_filter_num`, `max_iteration`, `cube_side_length`).
- **`config/mid360s.yaml`** (new): copied from `mid360.yaml` with `imu_topic: /livox/imu`,
  `mean_acc_norm: 1.0` and `gyr_cov: 50.0`. Comments cite the upstream issues.
- **`launch/*.launch.py`** (7 ports + 2 new): the ROS 1 `rviz` argument is kept, and `config_file`,
  `rviz_cfg` and `use_sim_time` are added. RViz2 runs with `nice`, as before.
  `livox_mid360s_driver.launch.py` forces `xfer_format: 1` and `publish_freq: 10.0`, and takes
  `driver_config` (default: driver2's installed `MID360s_config.json`).
- **`rviz_cfg/fast_lo.rviz`, `spinning.rviz`**: rewritten in RViz2 format with the same displays:
  `/cloud_registered` (surround, and currPoints with 1000 s decay), `/Laser_map` (fast_lo only, off),
  odometry, path and `/cloud_effected` (off). Fixed frame `camera_init`, third-person follower view.
- **`docker/`**: `ros:jazzy` base, apt dependencies including `libceres-dev`, Livox-SDK2 and
  livox_ros_driver2 (`./build.sh jazzy`). Workspace path `/home/ros2_ws`.
- **`README.md`**: ROS 2 section (change table), prerequisites, colcon build, `ros2 launch` usage,
  Mid-360s section, bag-conversion note.
- **`documents/INSTALL_ROS2_MID360S.md`** (new): hardware guide. `documents/` also holds this file and the changelog.

## 4. Verification

### 4.1 How the build was done

`libceres-dev` is not installed and sudo needs a password. For verification, the Ubuntu Ceres 2.2
packages and their dependencies (glog, gflags, SuiteSparse, METIS) were downloaded with
`apt-get download` and unpacked into a session scratch directory with `dpkg -x`. Two hard-coded `/usr`
paths in the unpacked glog CMake files were redirected there. **This was only for testing.** On a
real machine, `sudo apt install libceres-dev` replaces all of it. The build was done out of tree
(`colcon build --base-paths ~/Lipix_Calibration`), so the repository has no build artifacts.

Result: builds in about 33 s with no errors. The only remaining warnings come from third-party
code: `Py_SetProgramName` is deprecated (matplotlibcpp), and there are CMake developer warnings
from PCL's FindFLANN.

### 4.2 Tests and results

All tests ran with `ROS_DOMAIN_ID=87` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so nothing
reached the network or the real devices. `MPLBACKEND=Agg` was set so the plot does not block.

| # | Test | Result |
|---|---|---|
| 1 | Start the node with each of the 8 configs, then SIGINT | All start, print the right `lidar_type`, exit cleanly with the result summary |
| 2 | `ros2 param get` with `ouster.yaml` | Integer YAML values (`gyr_cov: 40`, `blind: 2`, ...) load; strings and arrays correct |
| 3 | `ros2 node info` / `ros2 topic info -v` | Subscriptions and publishers as in section 3; input QoS best-effort |
| 4 | Synthetic Mid-360s data, yaw-only motion, 14 s, epoch-scale stamps | 642 odometry, 642 cloud and 642 TF messages (50 Hz = 10 Hz × 5 cut frames). Final position error ≤ 1.6 cm, yaw error 0.002 rad. IMU read as 1 g. |
| 5 | Synthetic calibration, known extrinsic and 20 ms IMU delay, moderate 3-axis motion, 60 s | Rotation 4.008 / -3.001 / 90.002° (truth 4 / -3 / 90). Gravity -9.810. Translation x/y off (-0.03, -0.08 vs 0.10, -0.05 m); z correct. Time lag 7.4 ms. Initialization, Ceres solve, plot code, refinement and result file all ran. |
| 6 | Same, with stronger rotation (frequency × 2.2) | Init: rotation 4.009 / -2.996 / 90.007°. After refinement, translation (0.101, -0.051, 0.066) vs truth (0.10, -0.05, 0.08) m. Time lag again 7.4 ms. |
| 7 | Same, with zero true time offset | Stopped before it finished; no result |

The synthetic data generator (Python, rclpy) publishes `livox_ros_driver2/CustomMsg` at 10 Hz:
4000 points per scan, Mid-360-like vertical field of view (-7° to 52°), 4 scan lines, per-point
`offset_time` in ns, 5 mm noise, ray-cast against a 12 × 9 × 4 m room. It also publishes
`sensor_msgs/Imu` at 200 Hz in g, generated by differentiating the IMU pose derived from the
ground-truth extrinsic. The script is in the session scratch directory, **not in the repository**.

### 4.3 What the tests show

- The ROS 2 plumbing (messages, stamps, QoS, TF, parameters, shutdown) works end to end.
- The Ceres Manifold change is correct: both quaternion solves (LiDAR→IMU rotation, gravity) return
  the ground truth.
- Translation needs strong rotational excitation (test 5 vs 6). This matches upstream reports and
  is now in the install guide.
- Not tested: a real Mid-360s, real bags, the plot window on a desktop, the Docker image,
  non-Livox LiDARs with real data.

## 5. Known issues and open questions

1. **Time offset under-estimated (simulation).** Truth 20 ms, estimate 7.4 ms in both runs.
   The coarse cross-correlation chose a 0-step lag (20 ms resolution at 50 Hz), and the fine Ceres
   stage stopped at 7.4 ms. Unknown whether this also happens in upstream ROS 1 with the same data
   (likely, since this code path is unchanged apart from stamp conversion), or comes from the
   synthetic data. Next step: run test 7 (zero offset), then a larger offset (e.g. 60 ms), to see
   whether the error is a constant bias or proportional. For the Mid-360s built-in IMU the true
   offset should be only a few ms, so the practical impact is small.
2. The plot window blocks the node until closed (`plt::show(); plt::pause(0)`, upstream behaviour).
   During that time incoming data queues up (sized for ~100 s of IMU).
3. Outputs go to the source tree (`ROOT_DIR`), as upstream. A parameter for the output directory
   would be cleaner for installed deployments.
4. `map_file_path` and `runtime_pos_log_enable` are read but not used (upstream).
5. On the Lipix PC, Wi-Fi and the LiDAR share 192.168.1.0/24. The install guide adds a /32 route.

## 6. Next steps

1. ~~`sudo apt install libceres-dev` on the Lipix PC and build per the install guide.~~ Done (section 7).
2. First hardware calibration with the Mid-360s in an open space: 3–5 runs with bags recorded, then
   choose and average the values with `python_code/calib_results_to_slam.py`
   ([USING_CALIBRATION_RESULTS.md](USING_CALIBRATION_RESULTS.md)).
3. Resolve the time-offset accuracy question (section 5.1), ideally with a recorded hardware bag as well.
4. ~~Push `lipix/jazzy-port`.~~ Done. Open a PR to `main`.
5. Optional: keep the synthetic generator in the repo as a regression test; build and test the Docker image.

## 7. Follow-up (2026-12-12)

### 7.1 Live hardware check

Done with the Mid-360s connected to the Lipix PC, after `libceres-dev` 2.2 was installed and the
package was built following the install guide (`~/calib_ws`). Results are in [CHANGELOG.md](CHANGELOG.md)
under "Hardware check". In short:

- Driver data: 10 Hz CustomMsg with 4 lines and 0–100 ms per-point time; 200 Hz IMU at 0.99 g.
- LI-Init: 50 Hz live odometry.
- The stationary drift came from the laptop blocking the view, not from the software.

### 7.2 Using the results in SLAM

The result-to-SLAM step was checked against the Lipix_SLAM source:

- **Extrinsic.** Lipix_SLAM loads `extrinsic_T` / `extrinsic_R` as `Lidar_T_wrt_IMU` /
  `Lidar_R_wrt_IMU` (row-major). This is the same convention as LI-Init's "LiDAR to IMU" matrix, so
  the values are copied directly.
- **Time offset.** Lipix_SLAM's `imu_cbk` stamps IMU messages at `t − time_offset_lidar_to_imu`;
  LI-Init's `imu_cbk` at `t − (timediff_imu_wrt_lidar + time_lag_IMU_wtr_lidar)`, which is the
  reported "Time Lag IMU to LiDAR". The direction is the same, so the value is copied with its sign.
  This replaces the earlier "try both signs" advice in the install guide.
- **Clock domains.** The reported lag includes `timediff_imu_wrt_lidar`, which LI-Init sets when the
  stamps differ by more than 1 s. The upstream sample result shows 1716257158.9 s for that reason.
  Such values describe a clock difference and are not used as a SLAM time offset.
- **Result file.** Opened with `ios::out` at start-up, so every run overwrites it.
- **Degrees.** The "degree" line uses ×57.3 instead of 180/π.

`python_code/calib_results_to_slam.py` implements the selection rules. It was tested with generated
result files (3 good runs, an outlier, bad gravity, an unfinished run) and with the upstream sample
(clock-domain lag): all were classified as expected, and the averages were checked by hand.
