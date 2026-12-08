#!/usr/bin/env -S python3 -s
"""Check the pad Kalman filter against the raw tag detections in a bag.

Record (while flying a landing):
  ros2 bag record /tf /fmu/out/vehicle_attitude /fmu/out/vehicle_local_position \\
      /velocity_setpoint_control/pad_ned_rel /velocity_setpoint_control/pad_estimate \\
      /velocity_setpoint_control/deck_tilt /velocity_setpoint_control/deck_level \\
      /velocity_setpoint_control/robust_reference /velocity_setpoint_control/accel_setpoint \\
      /velocity_setpoint_control/u_hat

Then:
  ros2 run autonomous_landing analyze_pad_bag.py <bag_dir> [--out plot.png]

Prints detection rate / gaps, raw detection noise vs. the noise model in landing.yaml,
how far the estimate is from the raw detections, and whether it lags; saves a plot.
(`python3 -s` in the shebang: the system matplotlib needs the system numpy.)
"""

import argparse
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import PointStamped
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

RAW = '/velocity_setpoint_control/pad_ned_rel'
EST = '/velocity_setpoint_control/pad_estimate'

# Noise model defaults from config/landing.yaml (pad_kf.*)
SIGMA_XY0, SIGMA_XY_PER_M = 0.02, 0.01
SIGMA_Z0, SIGMA_Z_PER_M = 0.03, 0.03


def read(bag: Path, camera_frame: str, tag_frame: str):
    meta = (bag / 'metadata.yaml').read_text()
    storage_id = 'mcap' if 'storage_identifier: mcap' in meta else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = {t.name for t in reader.get_all_topics_and_types()}
    for t in (RAW, EST):
        if t not in topics:
            raise SystemExit(f'{bag}: topic {t} missing (found {sorted(topics)})')

    out = {RAW: [], EST: [], 'det': []}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic in (RAW, EST):
            m = deserialize_message(data, PointStamped)
            out[topic].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.point.x, m.point.y, m.point.z))
        elif topic == '/tf':
            for tf in deserialize_message(data, TFMessage).transforms:
                if tf.header.frame_id == camera_frame and tf.child_frame_id == tag_frame:
                    out['det'].append(tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9)
    return np.array(out[RAW]), np.array(out[EST]), np.array(out['det'])


def smooth(t, y, window_s):
    """Centred moving average over +/- window_s/2 (for separating noise from motion)."""
    out = np.empty_like(y)
    for i, ti in enumerate(t):
        m = np.abs(t - ti) <= window_s / 2
        out[i] = y[m].mean(axis=0)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', type=Path)
    ap.add_argument('--out', type=Path, help='plot file (default: <bag>/pad_filter.png)')
    ap.add_argument('--camera-frame', default='camera')
    ap.add_argument('--tag-frame', default='landing_pad')
    args = ap.parse_args()
    bag = args.bag.expanduser().resolve()

    raw, est, det = read(bag, args.camera_frame, args.tag_frame)
    if len(raw) < 10:
        raise SystemExit(f'Only {len(raw)} raw detections in {RAW}')
    t0 = raw[0, 0] if len(est) == 0 else min(raw[0, 0], est[0, 0])
    tr, pr = raw[:, 0] - t0, raw[:, 1:]

    # --- Detections ---
    print(f'Raw detections (pad_ned_rel): {len(raw)} over {tr[-1]:.1f} s; apriltag /tf: {len(det)}')
    if len(det) > len(raw):
        print(f'  {len(det) - len(raw)} detections were dropped before the filter (attitude not available at image time)')
    gaps = np.diff(tr)
    big = gaps > 0.2
    print(f'  rate {1 / np.median(gaps):.1f} Hz (median), {big.sum()} gaps > 0.2 s, longest {gaps.max():.2f} s')

    # --- Raw noise vs model ---
    resid = pr - smooth(tr, pr, 0.3)  # what changes faster than 0.3 s is treated as noise
    rng = np.linalg.norm(pr, axis=1)
    print('\nRaw detection noise (deviation from 0.3 s moving average) vs noise model:')
    print(f'  {"range":>9} {"n":>5} {"std x":>7} {"std y":>7} {"std z":>7} | {"model xy":>8} {"model z":>8}')
    for lo, hi in [(0, 1), (1, 2), (2, 3), (3, 4), (4, 6), (6, 20)]:
        m = (rng >= lo) & (rng < hi)
        if m.sum() < 10:
            continue
        s = resid[m].std(axis=0)
        mid = rng[m].mean()
        print(f'  {lo:>3}-{hi:<3} m {m.sum():>5} {s[0]:7.3f} {s[1]:7.3f} {s[2]:7.3f} | '
              f'{SIGMA_XY0 + SIGMA_XY_PER_M * mid:8.3f} {SIGMA_Z0 + SIGMA_Z_PER_M * mid:8.3f}')
    print('  (std above the model -> raise pad_kf.sigma_meas_*; far below -> lower them for a faster filter)')

    # --- Estimate vs raw ---
    if len(est) < 5:
        print(f'\nOnly {len(est)} filtered estimates: they are published only in Patrol/PadLanding.')
    else:
        te, pe = est[:, 0] - t0, est[:, 1:]
        print(f'\nFiltered estimates (pad_estimate): {len(est)} over {te[-1] - te[0]:.1f} s')
        # Compare estimate with the raw detection closest in time (both stamps are ROS time;
        # raw is at the exposure time, the estimate at publish time)
        idx = np.clip(np.searchsorted(tr, te), 1, len(tr) - 1)
        idx -= (te - tr[idx - 1]) < (tr[idx] - te)
        close = np.abs(tr[idx] - te) < 0.1
        if close.sum() >= 5:
            d = pe[close] - pr[idx[close]]
            print(f'  estimate - raw (|dt| < 0.1 s, n={close.sum()}): mean {np.round(d.mean(axis=0), 3)} m, '
                  f'std {np.round(d.std(axis=0), 3)} m')

        # Lag: shift the estimate in time to best match the smoothed raw track
        pr_s = smooth(tr, pr, 0.3)
        shifts = np.arange(-0.3, 0.3001, 0.005)
        err = []
        for s in shifts:
            ok = (te + s >= tr[0]) & (te + s <= tr[-1])
            if ok.sum() < 5:
                err.append(np.inf)
                continue
            ref = np.stack([np.interp(te[ok] + s, tr, pr_s[:, k]) for k in range(3)], axis=1)
            err.append(np.mean(np.linalg.norm(pe[ok] - ref, axis=1)))
        best = shifts[int(np.argmin(err))]
        # Raw points are stamped at image arrival and describe the exposure (camera_delay earlier);
        # the estimate is predicted to its publish time. So a good filter runs AHEAD of the raw
        # track by about camera_delay; behind it (negative) means it lags.
        if best >= 0:
            print(f'  estimate runs {best * 1000:.0f} ms ahead of the raw track (expected: about camera_delay_us; OK)')
        else:
            print(f'  estimate LAGS the raw track by {-best * 1000:.0f} ms -> raise pad_kf.sigma_drone_vel '
                  'or lower pad_kf.sigma_meas_*')

        # Smoothness
        def jitter(t, p):
            v = np.diff(p, axis=0) / np.diff(t)[:, None]
            return np.std(np.diff(v, axis=0), axis=0)
        print(f'  jitter (std of velocity change per sample): raw {np.round(jitter(tr, pr), 2)}, '
              f'estimate {np.round(jitter(te, pe), 2)} m/s')

    # --- Plot ---
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    for k, name in enumerate(['north x [m]', 'east y [m]', 'down z = height [m]']):
        ax = axes[k]
        ax.plot(tr, pr[:, k], '.', ms=3, color='0.6', label='raw detection (pad_ned_rel)')
        if len(est):
            ax.plot(est[:, 0] - t0, est[:, k + 1], '-', lw=1.5, color='C0', label='Kalman estimate (pad_estimate)')
        ax.set_ylabel(name)
        ax.grid(alpha=0.3)
    axes[0].legend(loc='upper right')
    axes[0].set_title(f'Pad position relative to the drone (NED) - {bag.name}')
    axes[3].plot(tr, np.linalg.norm(resid, axis=1), '.', ms=3, color='C3')
    axes[3].set_ylabel('raw noise |resid| [m]')
    axes[3].set_xlabel('time [s]')
    axes[3].grid(alpha=0.3)
    for g in np.where(big)[0]:
        for ax in axes:
            ax.axvspan(tr[g], tr[g + 1], color='C1', alpha=0.15, lw=0)
    fig.tight_layout()
    out = args.out or bag / 'pad_filter.png'
    fig.savefig(out, dpi=110)
    print(f'\nPlot: {out}  (orange bands = detection gaps > 0.2 s)')


if __name__ == '__main__':
    main()
