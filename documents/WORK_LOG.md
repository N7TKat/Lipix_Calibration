# Work log: LiDAR–IMU calibration for Lipix

What has been done on branch `lipix/jazzy-port`, what the first hardware calibration gave, and
what is still open. Last updated 2026-12-30.

Related documents:

| Document | Content |
|---|---|
| [CHANGELOG.md](CHANGELOG.md) | Changes to the repository |
| [ROS2_PORT_DETAILS.md](ROS2_PORT_DETAILS.md) | Design decisions, file-by-file changes, simulation tests |
| [INSTALL_ROS2_MID360S.md](INSTALL_ROS2_MID360S.md) | Install, network and calibration procedure |
| [USING_CALIBRATION_RESULTS.md](USING_CALIBRATION_RESULTS.md) | Which values go into SLAM and how to choose them |

## 1. Summary

- LI-Init now runs on ROS 2 Jazzy with the Livox Mid-360s and its built-in IMU.
- One calibration run on the real sensor finished and passed its checks (2026-12-12).
- Its result is close to the factory extrinsic: 0.86° in rotation and 2.2 cm in translation.
- One run is not enough to settle the values. The guide asks for 3–5.
- The Lipix_SLAM source config still holds the factory values.

## 2. What was done

| When | Work | Reference |
|---|---|---|
| 2026-12-12 | Ported the package from ROS 1 to ROS 2 Jazzy, added Mid-360s config and launch files | commit `6aeb3ee` |
| 2026-12-12 | Tested the port with synthetic data (known extrinsic) | [ROS2_PORT_DETAILS.md](ROS2_PORT_DETAILS.md), section 4 |
| 2026-12-12 | Checked the live Mid-360s data path on the Lipix PC | [CHANGELOG.md](CHANGELOG.md), "Hardware check" |
| 2026-12-12 | Wrote the guide and script for using results in SLAM | commit `e9eb107` |
| 2026-12-12 21:42 | First calibration run on the real Mid-360s | section 3 |

## 3. First hardware calibration (run `20261212_214225`)

### 3.1 Result (refinement block)

| Quantity | Value |
|---|---|
| Rotation LiDAR to IMU (roll, pitch, yaw) | -0.054°, 0.493°, 0.702° |
| Translation LiDAR to IMU | -0.025096, -0.035192, 0.031485 m |
| Time lag IMU to LiDAR | -0.012161 s |
| Gyroscope bias | 0.0078, -0.0068, -0.0071 rad/s |
| Accelerometer bias | -0.0096, 0.0138, -0.0032 m/s² |
| Gravity length | 9.799 m/s² |

In the SLAM config format:

```yaml
common:
    time_offset_lidar_to_imu: -0.0122
mapping:
    extrinsic_T: [ -0.025096, -0.035192, 0.031485 ]
    extrinsic_R: [ 0.999888, -0.012255, 0.008596,
                   0.012247, 0.999924, 0.001039,
                   -0.008608, -0.000934, 0.999963 ]
```

### 3.2 Quality checks

Limits are from [USING_CALIBRATION_RESULTS.md](USING_CALIBRATION_RESULTS.md), section 3.

| Check | Limit | This run |
|---|---|---|
| Refinement block present | yes | yes |
| Gravity length | 9.81 ± 0.1 m/s² | 9.799, good |
| Change from initialization to refinement, rotation | ≲ 1° | 0.37°, good |
| Change from initialization to refinement, translation | ≲ 2 cm | **2.3 cm, slightly over** |
| Gyroscope bias | ≲ 0.05 rad/s | good |
| Accelerometer bias | ≲ 0.3 m/s² | good |

The run record saved by the Lipix application marks it as passed, with one warning: the estimate
moved 0.37° and 2.3 cm during refinement, and more motion would settle it.

### 3.3 Compared with the factory value

| | Factory (Lipix_SLAM) | This run | Difference |
|---|---|---|---|
| `extrinsic_T` (m) | -0.011, -0.02329, 0.04412 | -0.0251, -0.0352, 0.0315 | 2.2 cm |
| `extrinsic_R` | identity | about 0.9° from identity | 0.86° |
| Time offset (s) | 0.0 | -0.0122 | 12 ms |

The difference is within what the guide expects for a good result. The time offset is larger than
the "few milliseconds" expected for the built-in IMU. It comes from one run, and the estimate was
inaccurate in simulation, so treat it as approximate.

### 3.4 Where the values were applied

- 2026-12-12 21:43: applied to the development bench config of the Lipix application
  (`Liviz3D/build/lipix_dev/bench/slam.yaml`), with a backup of the previous file.
- Checked on 2026-12-30: that bench file holds the factory values again, and so does
  `Lipix_SLAM/config/mid360s.yaml`. **The calibration is not in use in either file.**
- No installed (packaged) config was found on the PC.

## 4. Files from the run

In the repository (committed):

| File | Content |
|---|---|
| `result/Initialization_result.txt` | Initialization and refinement results |
| `Log/IMU_meas.txt`, `Log/LiDAR_meas.txt` | Angular velocity and acceleration used by the solver |
| `Log/IMU_before_filter.txt`, `Log/Lidar_before_filter.txt` | Collected motion before filtering (about 21 s) |
| `Log/Lidar_omg_after_rot.txt`, `Log/acc_cost.txt` | Solver residual data |
| `Log/imu.txt`, `Log/mat_out.txt` | IMU samples and filter state |

These replace the sample files that came with upstream. The next run overwrites them.

Outside the repository, on the Lipix PC under `~/LIDAR_STORAGE`:

- `CALIB_RESULTS/run_20261212_214225.txt` and `.json`: copy of the result and the run record
- `CALIB_RESULTS/applied.jsonl`: what was applied, where, and the values before
- `BAG_FILE/calib_20261212_130527`: a 68 s calibration bag recorded at 13:05. It is **not** the data
  of the 21:42 run, and no bag of that run was found there.

## 5. Open items

1. Do 2–4 more calibration runs with the same mounting, in an open space, with more motion.
   Record a bag for each.
2. Average the good runs with `python_code/calib_results_to_slam.py`.
3. Put the values into Lipix_SLAM and compare old and new on the same bag
   ([USING_CALIBRATION_RESULTS.md](USING_CALIBRATION_RESULTS.md), section 6).
4. Settle the time-offset accuracy ([ROS2_PORT_DETAILS.md](ROS2_PORT_DETAILS.md), section 5).
5. Update the paths in the guides. They say `~/Lipix_Calibration` and `~/Lipix_SLAM`; on the Lipix PC
   the repositories are now at `~/calib_ws/src/Lipix_Calibration` and `~/lidar_ws/src/Lipix_SLAM`.
6. Build and test the Docker image; test the ROS 1 bag conversion.
7. Open a PR from `lipix/jazzy-port` to `main`.
