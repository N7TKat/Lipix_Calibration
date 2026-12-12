## Robust Real-time LiDAR-inertial Initialization

**LI-Init** is a robust, real-time initialization method for LiDAR-inertial system. The proposed method calibrates the temporal offset and extrinsic parameter between LiDARs and IMUs, and also the gravity vector and IMU bias. Our method does not require any target or extra sensor, specific structured environment, prior environment point map or initial values of extrinsic and time offset. Our package address following key issues:

1. A robust LiDAR odometry (**FAST-LO**) modified from FAST-LIO2.
2. Fast and robust **temporal offset and extrinsic parameter calibration** between LiDAR and IMU without any hardware setup.
3. Support **multiple LiDAR types**: both mechanical spinning LiDAR (Hesai, Velodyne, Ouster) and solid-state LiDAR ( Livox Avia/Mid360)
4. Seamlessly merged into FAST-LIO2, as a robust initialization module.

**Contributors**: [Fangcheng Zhu 朱方程](https://github.com/zfc-zfc)， [Yunfan Ren 任云帆](https://github.com/RENyunfan)， [Wei Xu 徐威](https://github.com/XW-HKU)， [Yixi Cai 蔡逸熙](https://github.com/Ecstasy-EC)

### Pipeline

<div align="center"><img src="image/pipeline.png" width=100% /></div>

### Excite the Sensors

<div align="center"><img src="image/Excitation.gif" width=100% /></div>

### Related Paper

our related papers are now available:  [Robust Real-time LiDAR-inertial Initialization](https://ieeexplore.ieee.org/document/9982225)

If our code is used in your project, please cite our paper following the bibtex below:
```
@inproceedings{zhu2022robust,
  title={Robust real-time lidar-inertial initialization},
  author={Zhu, Fangcheng and Ren, Yunfan and Zhang, Fu},
  booktitle={2022 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  pages={3948--3955},
  year={2022},
  organization={IEEE}
}
```

### Related Video:

our accompanying videos are now available on **YouTube** (click below images to open) and [Bilibili](https://www.bilibili.com/video/BV1ZS4y127mW?spm_id_from=333.337.search-card.all.click).

<div align="center">
    <a href="https://www.youtube.com/watch?v=WiHgcPpKwvU" target="_blank">
    <img src="image/video_cover.png" width=70% />
</div>



## ROS 2 (Jazzy) port

This branch is a port of LI-Init from ROS 1 (catkin) to **ROS 2 Jazzy** (ament / colcon, Ubuntu 24.04).
The algorithm is unchanged. What changed:

| Area | ROS 1 | ROS 2 Jazzy |
|---|---|---|
| Build | catkin | ament_cmake, C++17 |
| Livox input | `livox_ros_driver/CustomMsg` | `livox_ros_driver2/msg/CustomMsg` |
| Ceres | 2.0, `QuaternionParameterization` | 2.2 (`libceres-dev`), `QuaternionManifold` (2.0 still compiles) |
| TF | `tf` | `tf2_ros` |
| Launch | `launch/*.launch` | `launch/*.launch.py` |
| Parameters | `rosparam` YAML | `/**: ros__parameters:` YAML, all values in `config/*.yaml` |
| RViz | rviz | rviz2 (`rviz_cfg/*.rviz` converted) |

Node name is `laser_mapping`; topic names (`/cloud_registered`, `/aft_mapped_to_init`, `/path`, ...) and the
`camera_init` / `aft_mapped` frames are the same as before. Results, logs and PCDs are still written into the
package **source** directory (`result/`, `Log/`, `PCD/`).

## 1. Prerequisites

### 1.1 **Ubuntu** and **ROS 2**

Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html).

### 1.2. **PCL, Eigen, Ceres, Python**

```
sudo apt install libpcl-dev libeigen3-dev libceres-dev python3-dev python3-numpy python3-matplotlib \
                 ros-jazzy-pcl-conversions ros-jazzy-tf2-ros ros-jazzy-rviz2
```

`libceres-dev` on Ubuntu 24.04 is Ceres 2.2. matplotlib is used to plot the initialization result.

### 1.3. **Livox-SDK2 and livox_ros_driver2**

Install [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) and build
[livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) in its own workspace
(`./build.sh jazzy`). LI-Init depends on its `CustomMsg`, so source it before building or running LI-Init:

```
source ~/ws_livox/install/setup.bash
```

For Livox LiDARs (`lidar_type: 1`) the driver must publish `CustomMsg` (`xfer_format = 1`) at 10 Hz.

### 1.4. **Getting start with Docker**

The Dockerfile builds a Jazzy image with all of the above. See [docker_start.md](./docker/docker_start.md).

## 2. Build

```
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <this repository> LiDAR_IMU_Init
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ws_livox/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 3. Run Your Own Data

**Please make sure the unit of your input angular velocity is rad/s.** If it is degree/s, please refer to https://github.com/hku-mars/LiDAR_IMU_Init/issues/43.

**Please make sure the parameters in config/xxx.yaml are correct before running the project.**

**It is highly recommended to stay still for more than 5 seconds after launch the algorithm, for accumulating dense initial map.**

It is highly recommended to run LI-Init and record your own data simultaneously, because our algorithm is able to automatically detect the degree of excitation and instruct users how to give sufficient excitation (e.g. rotate or move along which direction).

Theoretically livox_avia.launch.py supports mid-70, mid-40 LiDARs.

**Note:** The code of LI-Init contains the initialization module and sequential FAST-LIO. If you run the code of LI-Init, it will first do initialization (if suffienct excitation is given, it will tell you the extrinsic transformation and temporal offset) and then it will switch into FAST-LIO. **Thus, if you want to run FAST-LIO on your own data but unfortunately the LiDAR and IMU are not synchronized or calibrated before, you can directly run LI-Init**. As for R3LIVE, you can write the extrinsic and temporal offset between LiDAR and IMU obtained by LI-Init into the config file of R3LIVE.

### Livox Mid-360s (built-in IMU)

Step-by-step hardware setup (network, driver, calibration procedure, using the result in SLAM):
[documents/INSTALL_ROS2_MID360S.md](documents/INSTALL_ROS2_MID360S.md).

`config/mid360s.yaml` uses the Mid-360s built-in IMU on `/livox/imu` (`mean_acc_norm: 1.0`, because
livox_ros_driver2 reports its acceleration in g). Two launch files:

```
# Live: starts livox_ros_driver2 (CustomMsg, 10 Hz) + LI-Init + RViz2.
# Set the LiDAR / host IPs in the driver's MID360s_config.json, or pass your own file.
ros2 launch lidar_imu_init livox_mid360s_driver.launch.py
ros2 launch lidar_imu_init livox_mid360s_driver.launch.py driver_config:=/path/to/MID360s_config.json

# Driver already running, or replaying a bag:
ros2 launch lidar_imu_init livox_mid360s.launch.py
```

`config/mid360.yaml` / `livox_mid360.launch.py` keep the original setup (Mid-360 with an external IMU on
`/mavros/imu/data_raw`, `mean_acc_norm: 9.805`).

### Important parameters

Edit `config/xxx.yaml` to set the below parameters:

* `lid_topic`:  Topic name of LiDAR pointcloud.
* `imu_topic`:  Topic name of IMU measurements.

* `cut_frame_num`: Split one frame into sub-frames, to improve the odom frequency. Must be positive integers.
* `orig_odom_freq` (Hz): Original LiDAR input frequency. For most LiDARs, the input frequency is 10 Hz. It is recommended that cut_frame_num * orig_odom_freq = 30 for mechinical spinning LiDAR,  cut_frame_num * orig_odom_freq = 50 for livox LiDARs.
* `mean_acc_norm` (m/s^2):  The acceleration norm when IMU is stationary. Usually, 9.805 for normal IMU, 1 for livox built-in IMU.
* `data_accum_length`: A threshold to assess if the data is enough for initialization. Too small may lead to bad-quality results.
* `online_refine_time` (second):  The time of extrinsic refinement with FAST-LIO2. About 15~30 seconds of refinement is recommended.
* `filter_size_surf` (meter):  It is recommended that filter_size_surf = 0.05~0.15 for indoor scenes, filter_size_surf = 0.5 for outdoor scenes.
* `filter_size_map` (meter): It is recommended that filter_size_map = 0.15~0.25 for indoor scenes, filter_size_map = 0.5 for outdoor scenes.



After setting the correct topic name and parameters, you can directly run **LI-Init** with your own data..

```
cd ~/ros2_ws
source install/setup.bash
ros2 launch lidar_imu_init xxx.launch.py                    # e.g. livox_mid360s.launch.py, velodyne.launch.py
ros2 launch lidar_imu_init xxx.launch.py rviz:=false        # without RViz2
ros2 launch lidar_imu_init xxx.launch.py config_file:=/path/to/my.yaml
```

Available launch files: `livox_avia`, `livox_horizon`, `livox_mid360`, `livox_mid360s`, `livox_mid360s_driver`,
`ouster`, `hesai_pandarXT`, `robosense`, `velodyne` (all `*.launch.py`).

Parameter files are standard ROS 2 YAML (`/**: ros__parameters:`). Integer values are accepted for
floating-point parameters (e.g. `gyr_cov: 2`).

After initialization and refinement finished, the result would be written into `ros2_ws/src/LiDAR_IMU_Init/result/Initialization_result.txt`

## 4. Rosbag Example

Download our test bags here: [Lidar IMU Initialization Datasets](https://drive.google.com/drive/folders/1PVbJ7Tj5FOFE0pkVJ_k3_ata-5j9UwR3?usp=sharing).

The datasets are ROS 1 bags. Convert them for ROS 2 with [rosbags](https://gitlab.com/ternaris/rosbags)
(`pip install rosbags`, then `rosbags-convert --src xxx.bag --dst xxx_ros2`). Livox bags use
`livox_ros_driver/CustomMsg`; LI-Init on ROS 2 subscribes to `livox_ros_driver2/msg/CustomMsg` (same fields),
so the type has to be renamed during conversion. This conversion path has not been tested with the port yet.

Use `ros2 bag info xxx_ros2` to get the correct topic name, and play it with
`ros2 bag play xxx_ros2 --clock` together with `use_sim_time:=true` on the launch file.

**Please note**: if the tested IMU is Livox built-in IMU, *mean_acc_norm* should be 1. If the IMU is Pixhawk IMU, *mean_acc_norm* should be 9.805.

Here are the pointcloud map constructed by our LiDAR odometry (FAST-LO).

<div align="center"><img src="image/point_map.png" width=100% /></div>

<div align="center"><img src="image/point_map1.png" width=100% /></div>

## 5. Acknowledgments

Thanks for [HKU MaRS Lab](https://github.com/hku-mars),  [Fast-LIO2](https://github.com/hku-mars/FAST_LIO) (Fast Direct LiDAR-inertial Odometry) and [ikd-tree](https://github.com/hku-mars/ikd-Tree).

Thanks for [Livox Technology](https://www.livoxtech.com/) for equipment support.



## 6. Run FAST-LIO2 with LI-Init Results

The most important parameters for FAST-LIO are the **extrinsic rotation and translation matrix**, and the **time offset**. 

For the same device setup (the relative pose between IMU and LiDAR is fixed), **you can just write the extrinsic into FAST-LIO's configuration file**.

As for time offset, it depends on the synchronization mechanism of the lidar and IMU. For pixhawk IMU, as far as I know, the timestamp is PC time. If the lidar's timestamp is also PC time, then the time offset might be the same. You can bypass temporal initialization next time. But for some lidars like Livox avia/horizon, the timestamp origin is the moment when the lidar is powered on. So, if you power it off and power it on again, the timestamp counts from 0. In this condition, temporal initialization is necessary at each time the lidar is powered on. So, you can run LI-Init once, record the time offset; then power off the lidar and IMU for minutes, then power on them and calibrate time offset again. **If the time offset are close,** it means you may **bypass time offset initialization** next time. Just **write down the time offset into time_diff_lidar_to_imu** of FAST-LIO's configuration file.

As for IMU bias and gravity, FAST-LIO can refine them online. You don't need to write these prameters.

## 7. License

The source code is released under [GPLv2](http://www.gnu.org/licenses/) license.

We are still working on improving the performance and reliability of our codes. For any technical issues, please contact us via email [zhufc@connect.hku.hk](mailto:zhufc@connect.hku.hk). For commercial use, please contact Dr. Fu Zhang [fuzhang@hku.hk](mailto:fuzhang@hku.hk).
