# LI-Init on ROS 2 Jazzy with a Livox Mid-360s: install and calibration guide

This guide takes you from a fresh checkout to a LiDAR–IMU calibration result on real hardware:
the Livox Mid-360s and its **built-in IMU**, on Ubuntu 24.04 with ROS 2 Jazzy. At the end you copy
the result into the Lipix_SLAM configuration.

What you get from LI-Init:

- the rotation and translation from the LiDAR to the IMU (extrinsic)
- the time offset between IMU and LiDAR
- the IMU biases and the gravity vector

Plan about 30 minutes for the installation and 5–10 minutes for each calibration run.

---

## 1. System packages

ROS 2 Jazzy must already be installed (`/opt/ros/jazzy`). Then:

```bash
sudo apt update
sudo apt install -y libceres-dev libpcl-dev libeigen3-dev \
    python3-dev python3-numpy python3-matplotlib python3-tk \
    ros-jazzy-pcl-conversions ros-jazzy-tf2-ros ros-jazzy-rviz2
```

Check that Ceres is there (LI-Init needs it; on Ubuntu 24.04 it is version 2.2):

```bash
dpkg -s libceres-dev | grep Version     # expect 2.2.x
```

## 2. Livox-SDK2 and livox_ros_driver2

On the Lipix PC both are already done: Livox-SDK2 is installed in `/usr/local/lib`, and
livox_ros_driver2 (with Mid-360s support) is built in `~/ws_livox`. Check:

```bash
ls /usr/local/lib/liblivox_lidar_sdk_shared.so
ls ~/ws_livox/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json
```

If either is missing (new machine):

```bash
# Livox-SDK2
git clone https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
cmake -S ~/Livox-SDK2 -B ~/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release
cmake --build ~/Livox-SDK2/build -j"$(nproc)"
sudo cmake --install ~/Livox-SDK2/build

# livox_ros_driver2 (needs a version with Mid-360s support)
mkdir -p ~/ws_livox/src && cd ~/ws_livox/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd livox_ros_driver2
source /opt/ros/jazzy/setup.bash
./build.sh jazzy
```

## 3. Build LI-Init

Build it in its own workspace and point colcon at the repository:

```bash
mkdir -p ~/calib_ws && cd ~/calib_ws
source /opt/ros/jazzy/setup.bash
source ~/ws_livox/install/setup.bash          # LI-Init needs livox_ros_driver2's CustomMsg
colcon build --base-paths ~/Lipix_Calibration --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Expected end of the output: `Summary: 1 package finished`. Warnings about `Py_SetProgramName`
and `FindFLANN` are harmless.

In every new terminal you use for LI-Init:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_livox/install/setup.bash
source ~/calib_ws/install/setup.bash
```

Results and logs are written into the repository itself, not into the workspace:
`~/Lipix_Calibration/result/Initialization_result.txt` and `~/Lipix_Calibration/Log/`.

## 4. Network: connect the Mid-360s

The Mid-360s talks to the PC over Ethernet with fixed IPs. The driver config in `~/ws_livox`
currently uses:

| | IP |
|---|---|
| PC (host) | `192.168.1.50` |
| Mid-360s | `192.168.1.144` |

Confirm the LiDAR's IP before you start. Livox LiDARs usually ship as `192.168.1.1XX`, where XX is
the last two digits of the serial number. Livox Viewer 2 also shows it.

**This PC has a subnet clash.** The Wi-Fi (`wlo1`) is also on `192.168.1.0/24`
(currently `192.168.1.42`). With two interfaces on the same subnet, traffic to the LiDAR can leave
through Wi-Fi and the LiDAR is never found. Either switch Wi-Fi off while calibrating, or give the
Ethernet port a profile with an explicit route to the LiDAR (this survives reboots):

```bash
sudo nmcli connection add type ethernet ifname enp4s0 con-name livox \
    ipv4.method manual ipv4.addresses 192.168.1.50/24 \
    ipv4.never-default yes ipv4.routes "192.168.1.144/32"
sudo nmcli connection up livox

ip route get 192.168.1.144        # must say "dev enp4s0"
ping -c 3 192.168.1.144
```

If the LiDAR's IP is different, use it in the route and in the driver config below.

The firewall must allow UDP ports 56100–56501. If `sudo ufw status` says `active`:
`sudo ufw allow in on enp4s0`.

### Your own driver config

Don't edit the copy under `~/ws_livox/install` (a rebuild overwrites it). Copy it and pass it
to the launch file:

```bash
mkdir -p ~/livox_config
cp ~/ws_livox/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json ~/livox_config/
nano ~/livox_config/MID360s_config.json   # "host_ip" = PC IP, "lidar_configs"[0]."ip" = LiDAR IP
```

## 5. Check the sensor data (before calibrating)

Start only the driver:

```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

In a second terminal:

```bash
ros2 topic hz /livox/lidar      # about 10 Hz
ros2 topic hz /livox/imu        # about 200 Hz
ros2 topic info /livox/lidar    # Type: livox_ros_driver2/msg/CustomMsg
ros2 topic echo /livox/imu --once
```

With the sensor lying still, `linear_acceleration` must have a length of about **1.0**, because the
built-in IMU reports g, not m/s². That is why `config/mid360s.yaml` uses `mean_acc_norm: 1.0`.
If you see about 9.8, set `mean_acc_norm: 9.805` instead.

`msg_MID360s_launch.py` uses the config inside `~/ws_livox/install`. To test your own copy, use the
LI-Init launch file in the next step, which takes `driver_config:=`. Stop the driver (Ctrl-C) before
going on.

## 6. Run the calibration

### Mounting and environment

- Mount the LiDAR rigidly on the rig you will use for SLAM. The calibration is only valid for this mounting.
- Calibrate indoors, in a room with several walls, furniture and a ceiling within ~10 m.
  Avoid long empty corridors and open fields.
- The indoor filter sizes in `config/mid360s.yaml` (0.05 / 0.15 m) fit this. Outdoors, use 0.5 / 0.5.

### Start

Record a bag at the same time, so you can repeat the calibration offline. In terminal 1:

```bash
ros2 launch lidar_imu_init livox_mid360s_driver.launch.py \
    driver_config:=$HOME/livox_config/MID360s_config.json
```

In terminal 2:

```bash
ros2 bag record -o ~/LIDAR_STORAGE/BAG_FILE/calib_$(date +%Y%m%d_%H%M%S) /livox/lidar /livox/imu
```

### Procedure

1. **Stand still for at least 5 seconds** after launch. LI-Init builds its first map.
2. **Excite all axes.** The terminal shows progress bars, *Rotation around LiDAR X / Y / Z axis*.
   Rotate the rig back and forth around each axis until every bar is full. Move it along
   x, y and z as well. Rotate with fast, short swings rather than slow sweeps: the translation
   estimate gets better with strong angular acceleration. Keep the room in view.
3. When the bars are full you see
   `Data accumulation finished, Lidar IMU initialization begins.` and then `[Init Result]`.
4. **A plot window opens. LI-Init stops until you close it.** Close the window to continue.
5. **Refinement** (`online_refine_time`, 20 s): keep moving the rig until the progress bar
   reaches 100% and `[Final Result]` appears. The result is written to
   `~/Lipix_Calibration/result/Initialization_result.txt`.
6. Ctrl-C both terminals.

Run the calibration **3–5 times** and compare. A spread of about 1° in rotation and about 2 cm in
translation between runs is normal. Use the average.

### Repeat a calibration from a bag

```bash
ros2 launch lidar_imu_init livox_mid360s.launch.py use_sim_time:=true    # terminal 1
ros2 bag play ~/LIDAR_STORAGE/BAG_FILE/calib_<date> --clock               # terminal 2
```

## 7. Read the result and use it in Lipix_SLAM

Full guide, including how to choose and average several runs and a helper script:
[USING_CALIBRATION_RESULTS.md](USING_CALIBRATION_RESULTS.md). The short version follows.

`result/Initialization_result.txt` holds the initialization result and the refinement result.
**Each run overwrites it, so copy it after every run.** Use the **refinement result**, which comes
second in the file. For example:

```
Rotation LiDAR to IMU (degree)     =  ...
Translation LiDAR to IMU (meter)   =  tx ty tz
Time Lag IMU to LiDAR (second)     =  dt
...
Homogeneous Transformation Matrix from LiDAR to IMU:
 r11 r12 r13 tx
 r21 r22 r23 ty
 r31 r32 r33 tz
 0   0   0   1
```

In `~/Lipix_SLAM/config/mid360s.yaml`:

```yaml
mapping:
    extrinsic_T: [ tx, ty, tz ]
    extrinsic_R: [ r11, r12, r13,
                   r21, r22, r23,
                   r31, r32, r33 ]
```

Both programs use the same convention: a LiDAR point is moved into the IMU frame by `R * p + T`.

Sanity check: Lipix_SLAM currently uses the factory value `extrinsic_T: [-0.011, -0.02329, 0.04412]`
with no rotation (the Mid-360's built-in IMU position). If the Mid-360s has its IMU in the same place,
your result should be within a few centimetres and about a degree of this. A large difference means
the run did not have enough motion, or the IMU position differs on the Mid-360s. Check the datasheet.

**Time offset.** Copy "Time Lag IMU to LiDAR" into `common.time_offset_lidar_to_imu` with the
same sign; both programs shift the IMU stamps in the same direction. With the built-in IMU, expect
only a few milliseconds. A value above 1 s means the LiDAR and IMU are stamped with different
clocks: put `0.0` there and fix the time sync instead.

To keep the calibrated extrinsic fixed in SLAM, set `mapping.extrinsic_est_en: false`.

## 8. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| No `/livox/lidar` | IP or route wrong (section 4). Check `ip route get <lidar ip>`, ping, firewall, and the driver log. |
| `/livox/lidar` exists but LI-Init does nothing | The driver must publish CustomMsg (`xfer_format: 1`; the LI-Init driver launch file sets this). Check `ros2 topic info /livox/lidar`. |
| Everything freezes after the init result | The plot window is open. Close it. |
| No display (SSH) | Run with `MPLBACKEND=Agg` set in the environment. The plot is skipped instead of shown. |
| Odometry jumps or flies off | Driver frequency must be 10 Hz (`publish_freq: 10.0`, `orig_odom_freq: 10`). Avoid empty or degenerate scenes. |
| Init finishes very quickly and results vary a lot | Increase `initialization.data_accum_length` to 1000–1500 in `config/mid360s.yaml`. |
| Map looks layered or jittery during refinement | Lower `mapping.gyr_cov` (e.g. 50 → 10). Higher values protect the time-offset estimate. |
| `[WARN]: Online refinement not finished yet.` on exit | You stopped before refinement reached 100%. The printed values are the initialization result only. |
| Ceres not found when building | `sudo apt install libceres-dev`, then rebuild. |

After changing a config file, rebuild (step 3) or pass it directly:
`ros2 launch lidar_imu_init livox_mid360s_driver.launch.py config_file:=$HOME/Lipix_Calibration/config/mid360s.yaml`.

## What has been tested so far

- The package builds on this PC with ROS 2 Jazzy and Ceres 2.2.
- With every config file, the node starts, loads its parameters and shuts down cleanly.
- Synthetic Mid-360s-style data with a known extrinsic was used to exercise the whole chain
  (driver message format, odometry, initialization, Ceres solve, refinement, result file).
  The rotation and gravity were recovered to within 0.01° and 0.02 m/s².
- **Not yet tested:** a real Mid-360s, real bags, the Docker image, and the plot window on a desktop.
  Your first hardware run is the real test. Please keep the bag.
