#!/usr/bin/env python3
"""Pick and average LI-Init calibration results for the SLAM configuration (Lipix_SLAM / FAST-LIO).

Usage:
    python3 calib_results_to_slam.py run1.txt run2.txt run3.txt [--slam-config ~/Lipix_SLAM/config/mid360s.yaml]

Each file is a copy of result/Initialization_result.txt from one calibration run
(LI-Init overwrites that file on every run, so copy it after each run).

What the script does:
  1. Takes the "Refinement result" block of each file (falls back to "Initialization result" only
     with --allow-init-only).
  2. Rejects runs whose gravity length is not ~9.81 m/s^2.
  3. Averages rotation (chordal mean, projected back to a rotation matrix) and translation,
     drops runs that are far from the others, and averages again.
  4. Checks the time lag: values over 1 s are a clock-domain difference, not a calibration result.
  5. Prints the YAML lines for the SLAM config, and the difference to the current config if given.
"""
import argparse
import math
import re
import sys

import numpy as np

G = 9.81
GRAVITY_TOL = 0.10          # m/s^2, allowed deviation of |gravity| from 9.81
ROT_OUTLIER_DEG = 2.0       # runs further than this from the mean rotation are dropped
TRANS_OUTLIER_M = 0.04      # runs further than this from the mean translation are dropped
CLOCK_DOMAIN_S = 1.0        # |time lag| above this means LiDAR and IMU use different clocks

NUM = r'[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?'


def parse_block(text):
    """Parse one result block (the text after 'Initialization result:' or 'Refinement result:')."""
    def vec(label):
        m = re.search(re.escape(label) + r'[^=]*=\s*(' + NUM + r')\s+(' + NUM + r')\s+(' + NUM + r')', text)
        return np.array([float(m.group(i)) for i in (1, 2, 3)]) if m else None

    lag = re.search(r'Time Lag IMU to LiDAR[^=]*=\s*(' + NUM + ')', text)
    mat = re.search(r'Homogeneous Transformation Matrix from LiDAR to IMU:\s*\n((?:\s*' + NUM + r'(?:\s+' + NUM + r'){3}\s*\n){3})', text)
    if not (lag and mat):
        return None
    rows = [list(map(float, line.split())) for line in mat.group(1).strip().splitlines()]
    M = np.array(rows)
    return {
        'R': M[:, :3],
        't': M[:, 3],
        'lag': float(lag.group(1)),
        'gravity': vec('Gravity in World Frame'),
        'bias_g': vec('Bias of Gyroscope'),
        'bias_a': vec('Bias of Accelerometer'),
    }


def parse_file(path, allow_init_only):
    text = open(path).read()
    parts = re.split(r'^(Initialization result:|Refinement result:)\s*$', text, flags=re.M)
    blocks = {}
    for head, body in zip(parts[1::2], parts[2::2]):
        blocks['refine' if head.startswith('Refinement') else 'init'] = parse_block(body)
    if blocks.get('refine'):
        return blocks['refine'], 'refinement', blocks.get('init')
    if allow_init_only and blocks.get('init'):
        return blocks['init'], 'initialization only', None
    return None, 'no refinement result (run stopped too early)', blocks.get('init')


def project_to_so3(M):
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def rot_angle_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def euler_zyx_deg(R):
    """Same convention as LI-Init's RotMtoEuler: (roll x, pitch y, yaw z), R = Rz * Ry * Rx."""
    sy = math.hypot(R[0, 0], R[1, 0])
    return np.degrees([math.atan2(R[2, 1], R[2, 2]), math.atan2(-R[2, 0], sy), math.atan2(R[1, 0], R[0, 0])])


def mean_pose(runs):
    R = project_to_so3(sum(r['R'] for r in runs) / len(runs))
    t = sum(r['t'] for r in runs) / len(runs)
    return R, t


def load_slam_extrinsic(path):
    import yaml
    d = yaml.safe_load(open(path))
    params = next(iter(d.values()))['ros__parameters']
    m = params['mapping']
    return (np.array(m['extrinsic_R'], dtype=float).reshape(3, 3), np.array(m['extrinsic_T'], dtype=float),
            float(params.get('common', {}).get('time_offset_lidar_to_imu', 0.0)))


def fmt(v, n=6):
    return ', '.join(f'{x:.{n}f}' for x in v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('files', nargs='+', help='copies of result/Initialization_result.txt, one per run')
    ap.add_argument('--slam-config', help='SLAM YAML to compare with (e.g. ~/Lipix_SLAM/config/mid360s.yaml)')
    ap.add_argument('--allow-init-only', action='store_true',
                    help='also use runs that only have an initialization result')
    args = ap.parse_args()

    runs = []
    print('Runs')
    for path in args.files:
        res, kind, init = parse_file(path, args.allow_init_only)
        if res is None:
            print(f'  REJECT {path}: {kind}')
            continue
        g = np.linalg.norm(res['gravity']) if res['gravity'] is not None else float('nan')
        note = ''
        if not abs(g - G) <= GRAVITY_TOL:
            print(f'  REJECT {path}: |gravity| = {g:.3f} m/s^2 (expected {G} +/- {GRAVITY_TOL})')
            continue
        if init is not None and kind == 'refinement':
            d_rot, d_t = rot_angle_deg(init['R'], res['R']), np.linalg.norm(init['t'] - res['t'])
            note = f'  init->refine change {d_rot:.2f} deg / {d_t*100:.1f} cm'
        res['path'] = path
        runs.append(res)
        print(f'  use    {path}: {kind}, rot {fmt(euler_zyx_deg(res["R"]), 2)} deg, '
              f'trans {fmt(res["t"], 3)} m, lag {res["lag"]:.4f} s, |g| {g:.3f}{note}')

    if not runs:
        sys.exit('No usable runs.')

    R, t = mean_pose(runs)
    kept = [r for r in runs if rot_angle_deg(r['R'], R) <= ROT_OUTLIER_DEG and np.linalg.norm(r['t'] - t) <= TRANS_OUTLIER_M]
    kept_ids = {id(r) for r in kept}
    for r in runs:
        if id(r) not in kept_ids:
            print(f'  DROP   {r["path"]}: {rot_angle_deg(r["R"], R):.2f} deg / '
                  f'{np.linalg.norm(r["t"] - t)*100:.1f} cm away from the mean of all runs')
    if not kept:
        sys.exit('All runs disagree with each other: recalibrate with more excitation.')
    R, t = mean_pose(kept)

    rot_spread = max(rot_angle_deg(r['R'], R) for r in kept)
    trans_spread = max(np.linalg.norm(r['t'] - t) for r in kept)
    lags = np.array([r['lag'] for r in kept])

    print(f'\nAverage of {len(kept)} run(s)')
    print(f'  rotation    {fmt(euler_zyx_deg(R), 3)} deg (roll, pitch, yaw), spread {rot_spread:.2f} deg')
    print(f'  translation {fmt(t, 4)} m, spread {trans_spread*100:.1f} cm')
    if len(kept) < 3:
        print('  NOTE: fewer than 3 usable runs; the spread says little. 3-5 runs are recommended.')
    if rot_spread > 1.0 or trans_spread > 0.02:
        print('  NOTE: spread is larger than the ~1 deg / ~2 cm normally seen between good runs.')

    clock_domain = np.any(np.abs(lags) > CLOCK_DOMAIN_S)
    if clock_domain:
        lag_line = '0.0   # NOT from LI-Init: |time lag| > 1 s means LiDAR and IMU use different clocks'
        print(f'  time lag    {fmt(lags, 3)} s -> clock-domain difference, not usable as a time offset')
    else:
        lag_mean, lag_spread = float(lags.mean()), float(lags.max() - lags.min())
        lag_line = f'{lag_mean:.4f}'
        print(f'  time lag    mean {lag_mean*1000:.2f} ms, spread {lag_spread*1000:.2f} ms')

    print('\nPaste into the SLAM config (ros__parameters):')
    print('    common:')
    print(f'        time_offset_lidar_to_imu: {lag_line}')
    print('    mapping:')
    print(f'        extrinsic_T: [ {fmt(t)} ]')
    print(f'        extrinsic_R: [ {fmt(R[0])},')
    print(f'                       {fmt(R[1])},')
    print(f'                       {fmt(R[2])} ]')

    if args.slam_config:
        import os
        R0, t0, lag0 = load_slam_extrinsic(os.path.expanduser(args.slam_config))
        print(f'\nCompared with {args.slam_config}:')
        print(f'  rotation differs by    {rot_angle_deg(R0, R):.2f} deg')
        print(f'  translation differs by {np.linalg.norm(t0 - t)*100:.1f} cm  (current {fmt(t0, 4)})')
        print(f'  current time offset    {lag0} s')


if __name__ == '__main__':
    main()
