# Using LI-Init results in SLAM: which values to pick

This guide covers the step after calibration. It explains which numbers in LI-Init's result file
go into the SLAM configuration (Lipix_SLAM, a FAST-LIO2 variant), which ones don't, and how to
choose between several calibration runs. To run the calibration itself, see
[INSTALL_ROS2_MID360S.md](INSTALL_ROS2_MID360S.md).

## 1. Summary

| LI-Init output | Goes into SLAM? | Where |
|---|---|---|
| Homogeneous matrix: 3×3 rotation part | **Yes** | `mapping.extrinsic_R` (row by row) |
| Homogeneous matrix: last column / "Translation LiDAR to IMU" | **Yes** | `mapping.extrinsic_T` |
| "Time Lag IMU to LiDAR" | **Yes, if below 1 s** (same sign) | `common.time_offset_lidar_to_imu` |
| "Rotation LiDAR to IMU (degree)" | No, for reading only | use the matrix instead |
| Bias of gyroscope / accelerometer | No | SLAM estimates biases online |
| Gravity in world frame | No | used only as a quality check |

Use the **Refinement result** block, never the Initialization result, and average 3–5 good runs.
`python_code/calib_results_to_slam.py` does the selection and averaging for you (section 5).

## 2. The result file

Each run writes `~/Lipix_Calibration/result/Initialization_result.txt` and **overwrites the previous
run**. Copy it after every run:

```bash
mkdir -p ~/LIDAR_STORAGE/CALIB_RESULTS
cp ~/Lipix_Calibration/result/Initialization_result.txt \
   ~/LIDAR_STORAGE/CALIB_RESULTS/run_$(date +%Y%m%d_%H%M%S).txt
```

A complete run has two blocks:

```
Initialization result:          <- first estimate, right after the excitation phase
Rotation LiDAR to IMU (degree)     = ...
Translation LiDAR to IMU (meter)   = ...
Time Lag IMU to LiDAR (second)     = ...
Bias of Gyroscope  (rad/s)         = ...
Bias of Accelerometer (meters/s^2) = ...
Gravity in World Frame(meters/s^2) = ...
Homogeneous Transformation Matrix from LiDAR to IMU:
 r11 r12 r13 tx
 r21 r22 r23 ty
 r31 r32 r33 tz
 0   0   0   1

Refinement result:              <- after the online refinement (20 s). USE THIS ONE.
...same lines...
```

- **Refinement vs initialization.** The refinement result comes from LiDAR–inertial odometry with
  more data and is the more accurate one. If the file has no "Refinement result" block, the run was
  stopped before refinement finished: discard it.
- **Time lag is not refined.** It is the same number in both blocks.
- **Degrees are approximate.** The "Rotation (degree)" line uses a factor of 57.3 instead of 180/π
  (about 0.007 % too high) and is (roll, pitch, yaw). Take the rotation from the matrix.

## 3. Is a run good? Checks per run

| Check | Good | Reject the run if |
|---|---|---|
| Refinement block present | yes | missing (stopped early) |
| \|gravity\| = √(gx² + gy² + gz²) | 9.81 ± 0.1 m/s² | outside that range. Wrong `mean_acc_norm`, or bad data. |
| Change from initialization to refinement | ≲ 1° and ≲ 2 cm | much larger: weak excitation, the estimate is still moving |
| Time lag | a few ms (Mid-360s built-in IMU) | — see section 4.3 |
| Gyroscope bias | ≲ 0.05 rad/s | much larger: IMU data problem |
| Accelerometer bias | ≲ 0.3 m/s² | much larger: wrong units or bad excitation |

Gravity is expressed in the first LiDAR frame, so it does not have to point along −z. Check only
its length. The bias limits are rules of thumb for a MEMS IMU, not hard limits.

## 4. Choosing between runs

1. Do **3–5 runs** of the same, unchanged mounting. Record a bag each time.
2. Drop runs that fail section 3.
3. Compare the rest. Upstream reports about **1° rotation and 2 cm translation** spread between good
   runs (hku-mars/LiDAR_IMU_Init issue #90). A run further than ~2° or ~4 cm from the others is
   an outlier: drop it.
4. **Average** the remaining runs:
   - translation: plain average of `tx, ty, tz`;
   - rotation: average the 3×3 matrices and project back to a rotation matrix (SVD). Averaging
     Euler angles also works when they are close together and not near ±180°.
5. If the remaining runs still spread more than ~1° / 2 cm, the data is not good enough. Recalibrate
   in a more open space with faster, shorter rotations around all three axes.

### 4.1 Extrinsic: rotation and translation

Both programs use the same convention: a LiDAR point is moved into the IMU frame with
`p_IMU = R · p_LiDAR + T`. LI-Init's "LiDAR to IMU" matrix is exactly FAST-LIO's
`extrinsic_R` / `extrinsic_T`. Copy the numbers without inverting or transposing.
`extrinsic_R` is read row by row:

```yaml
mapping:
    extrinsic_T: [ tx, ty, tz ]
    extrinsic_R: [ r11, r12, r13,
                   r21, r22, r23,
                   r31, r32, r33 ]
```

### 4.2 Compare with the factory value

Lipix_SLAM currently uses `extrinsic_T: [-0.011, -0.02329, 0.04412]` and an identity rotation (the
Mid-360 IMU position). If the Mid-360s IMU sits in the same place, a good result is close to that:
rotation within about 1–2° and translation within a few cm.

- **Close:** the calibration confirms the factory value. Use the calibrated average, or keep the
  factory value. The difference is within the calibration accuracy.
- **Far off (several degrees or > 5 cm):** don't use it blindly. Check the Mid-360s datasheet for
  the IMU position, check the runs for weak excitation, and test both values on the same bag in
  SLAM (section 6).

### 4.3 Time offset

Lipix_SLAM shifts every IMU stamp by `− time_offset_lidar_to_imu`. LI-Init shifts IMU stamps by
`− (Time Lag IMU to LiDAR)`. The direction is the same, so **copy the value with its sign**.

| Reported time lag | Meaning | What to put in `time_offset_lidar_to_imu` |
|---|---|---|
| \|lag\| < 1 s, runs agree within a few ms | real offset between the sensors | the average |
| \|lag\| < 1 s, runs disagree a lot | not observable from these runs | `0.0`, and recalibrate |
| \|lag\| > 1 s (e.g. 1716257158.9) | LiDAR and IMU stamp with **different clocks** (e.g. LiDAR time since power-on) | `0.0`. Fix the clocks instead (time sync, or `time_sync_en`); a number like this changes at every power cycle |

For the Mid-360s with its built-in IMU, both are stamped by the same driver on the PC clock, so
expect only a few milliseconds. In simulation the port's estimate came out lower than the truth
(7 ms for a true 20 ms; see [ROS2_PORT_DETAILS.md](ROS2_PORT_DETAILS.md), section 5). Treat
values of a few ms as approximate.

### 4.4 Do not copy

- **IMU biases:** they change with temperature and at every power-on. FAST-LIO estimates them online.
- **Gravity:** depends on how the rig was held at the start of each run.

## 5. The helper script

`python_code/calib_results_to_slam.py` applies sections 3 and 4 to the saved result files.

```bash
python3 ~/Lipix_Calibration/python_code/calib_results_to_slam.py \
    ~/LIDAR_STORAGE/CALIB_RESULTS/run_*.txt \
    --slam-config ~/Lipix_SLAM/config/mid360s.yaml
```

It:

1. uses the Refinement block of each file and rejects files without one (`--allow-init-only`
   overrides this);
2. rejects runs whose gravity length is outside 9.81 ± 0.1 m/s²;
3. averages rotation (matrix mean projected to a rotation) and translation, drops runs more than
   2° / 4 cm from the mean, and averages again;
4. reports the spread and warns above ~1° / 2 cm or with fewer than 3 runs;
5. treats a time lag over 1 s as a clock-domain difference and writes `0.0` with a comment;
6. prints the YAML lines to paste, and the difference to the current SLAM config.

Example output (3 good runs, one outlier, one with bad gravity, one unfinished):

```
  REJECT run5_badgravity.txt: |gravity| = 9.500 m/s^2 (expected 9.81 +/- 0.1)
  REJECT run6_unfinished.txt: no refinement result (run stopped too early)
  DROP   run4_outlier.txt: 4.03 deg / 8.3 cm away from the mean of all runs

Average of 3 run(s)
  rotation    0.366, 0.000, 0.067 deg (roll, pitch, yaw), spread 0.39 deg
  translation -0.0110, -0.0233, 0.0437 m, spread 0.4 cm
  time lag    mean 3.00 ms, spread 2.00 ms

Paste into the SLAM config (ros__parameters):
    common:
        time_offset_lidar_to_imu: 0.0030
    mapping:
        extrinsic_T: [ -0.011000, -0.023333, 0.043667 ]
        extrinsic_R: [ 0.999999, -0.001164, 0.000012,
                       0.001164, 0.999979, -0.006395,
                       -0.000004, 0.006395, 0.999980 ]
```

The thresholds are constants at the top of the script.

## 6. Put it into Lipix_SLAM and confirm

1. Back up the config: `cp ~/Lipix_SLAM/config/mid360s.yaml ~/Lipix_SLAM/config/mid360s.yaml.bak`.
2. Paste `extrinsic_T`, `extrinsic_R` and `time_offset_lidar_to_imu` under `ros__parameters`.
3. Choose `mapping.extrinsic_est_en`:
   - `false` once you have a consistent average from 3+ runs. The extrinsic stays fixed, which
     avoids drift in feature-poor scenes.
   - `true` if you have only one run or the spread is large. SLAM keeps refining online.
4. Rebuild or reinstall Lipix_SLAM if it reads the config from its install folder.
5. **Confirm on data.** Replay the same bag with the old and the new config and compare:
   - walls and floors should look thinner and sharper, without double layers;
   - when you return to the start point, the start-to-end drift should be smaller;
   - fast rotations should not smear or twist the map.

   If the new values are not better, keep the factory values, and recalibrate with more excitation.
6. Record which runs and which values you used (date, run files, script output) in
   [CHANGELOG.md](CHANGELOG.md), so the team knows which calibration is in use.

## 7. When to recalibrate

- The LiDAR or the IMU was remounted, or the rig was knocked hard.
- You switch to an external IMU (then `mean_acc_norm` and the topic change; see `config/mid360.yaml`).
- SLAM maps start showing double walls or twisting during fast turns.
