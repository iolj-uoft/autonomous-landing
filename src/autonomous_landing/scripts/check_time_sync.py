#!/usr/bin/env python3
"""Measure the time offset between AprilTag detections and PX4 attitude from a ROS 2 bag.

Idea: on a LEVEL landing pad, the pad's tilt computed as
    R_ned_body(attitude at image time) * R_body_cam * R_cam_tag(PnP)
should be ~0 deg. If the attitude is taken at the wrong time, the drone's own tilt
leaks in. So we try many offsets and keep the one where the pad looks most level.

Record a bag while the drone ROCKS over the pad (tilt it back and forth a few times,
e.g. with keyboard_teleop) -- with a steady hover every offset looks equally good:

  ros2 bag record /tf /fmu/out/vehicle_attitude

Then:
  python3 check_time_sync.py <bag_dir>

Output: camera_delay_us, the launch arg of landing.launch.py (how long before the image
stamp the picture was taken).

Everything is on ROS time, as in velocity_setpoint_control: image stamps are ROS arrival
time (camera_info_sync re-stamps them), attitude samples are timed by when they arrived (the
bag's receive time). PX4's own timestamp_sample is not used: in the lockstep sim it counts sim
time and the uXRCE-DDS bridge's once-per-PX4-second re-sync makes it jump.
"""

import argparse
from pathlib import Path

import numpy as np
import rosbag2_py
from px4_msgs.msg import VehicleAttitude
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

ATT_TOPIC = '/fmu/out/vehicle_attitude'

# Camera optical (x right, y down, z out of lens) -> body FRD; must match R_body_cam() in time_sync.cpp
R_BODY_CAM = np.array([[0.0, -1.0, 0.0],
                       [1.0, 0.0, 0.0],
                       [0.0, 0.0, 1.0]])


def read_bag(bag_dir: Path, camera_frame: str, tag_frame: str):
    meta = (bag_dir / 'metadata.yaml').read_text()
    storage_id = 'mcap' if 'storage_identifier: mcap' in meta else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = {t.name for t in reader.get_all_topics_and_types()}
    missing = {'/tf', ATT_TOPIC} - topics
    if missing:
        raise SystemExit(f'{bag_dir}: missing topics {sorted(missing)} (found {sorted(topics)})')
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf', ATT_TOPIC]))

    det = []  # (recv_us, stamp_us, q_cam_tag xyzw)
    att = []  # (recv_us, sample_us, q_ned_frd xyzw)
    while reader.has_next():
        topic, data, recv_ns = reader.read_next()
        recv_us = recv_ns // 1000
        if topic == ATT_TOPIC:
            m = deserialize_message(data, VehicleAttitude)
            w, x, y, z = (float(v) for v in m.q)
            att.append((recv_us, int(m.timestamp_sample), (x, y, z, w)))
        else:
            for tf in deserialize_message(data, TFMessage).transforms:
                if tf.header.frame_id == camera_frame and tf.child_frame_id == tag_frame:
                    st = tf.header.stamp.sec * 1_000_000 + tf.header.stamp.nanosec // 1000
                    r = tf.transform.rotation
                    det.append((recv_us, st, (r.x, r.y, r.z, r.w)))
    if not det or not att:
        raise SystemExit(f'{bag_dir}: {len(det)} detections {camera_frame}->{tag_frame}, {len(att)} attitude samples')
    return det, att


def quat_to_matrix(q):
    """(N, 4) quaternions [x, y, z, w] -> (N, 3, 3) rotation matrices."""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


def slerp(att_t, att_q, t):
    """Attitude quaternions [x, y, z, w] at times t (inside att_t), slerped between neighbours."""
    i = np.clip(np.searchsorted(att_t, t, side='right') - 1, 0, len(att_t) - 2)
    a = ((t - att_t[i]) / (att_t[i + 1] - att_t[i]))[:, None]
    q0, q1 = att_q[i], att_q[i + 1].copy()
    d = np.sum(q0 * q1, axis=1)
    q1[d < 0] *= -1  # shortest path
    d = np.abs(d)[:, None]
    theta = np.arccos(np.clip(d, -1.0, 1.0))
    s = np.sin(theta)
    small = s[:, 0] < 1e-6
    w0 = np.where(small[:, None], 1 - a, np.sin((1 - a) * theta) / np.where(small[:, None], 1, s))
    w1 = np.where(small[:, None], a, np.sin(a * theta) / np.where(small[:, None], 1, s))
    return w0 * q0 + w1 * q1


def pad_tilt_deg(t_us, att_t, att_q, R_cam_tag_z):
    """Mean pad tilt [deg] if the attitude is sampled at t_us; NaN where out of range."""
    ok = (t_us >= att_t[0]) & (t_us <= att_t[-1])
    if ok.sum() < 10:
        return np.nan, ok
    R_ned_body = quat_to_matrix(slerp(att_t, att_q, t_us[ok]))  # (N, 3, 3)
    n = R_ned_body @ (R_BODY_CAM @ R_cam_tag_z[ok].T).T[..., None]  # pad normal in NED
    tilt = np.degrees(np.arccos(np.clip(-n[:, 2, 0], -1.0, 1.0)))
    return float(np.mean(tilt)), ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', type=Path)
    ap.add_argument('--camera-frame', default='camera')
    ap.add_argument('--tag-frame', default='landing_pad')
    ap.add_argument('--search-ms', type=float, default=300.0, help='search camera delays from -this to +this')
    ap.add_argument('--step-ms', type=float, default=1.0)
    args = ap.parse_args()

    det, att = read_bag(args.bag.expanduser(), args.camera_frame, args.tag_frame)
    det_recv = np.array([d[0] for d in det], dtype=np.int64)
    det_stamp = np.array([d[1] for d in det], dtype=np.int64)
    R_cam_tag_z = quat_to_matrix(np.array([d[2] for d in det]))[:, :, 2]  # tag z axis in camera frame

    # Attitude timed by arrival (like the controller), sorted, duplicates dropped
    att_t = np.array([a[0] for a in att], dtype=np.int64)
    order = np.argsort(att_t, kind='stable')
    att_t, att_q = att_t[order], np.array([att[i][2] for i in order])
    keep = np.concatenate([[True], np.diff(att_t) > 0])
    att_t, att_q = att_t[keep], att_q[keep]

    # --- Image stamps must tick with the bag (wall) clock ---
    wall = (det_recv.max() - det_recv.min()) * 1e-6
    cam_rate = np.polyfit((det_recv - det_recv[0]) * 1e-6, (det_stamp - det_stamp[0]) * 1e-6, 1)[0]
    latency_ms = (det_recv - det_stamp) / 1000
    print(f'{len(det)} detections, {len(att)} attitude samples, {wall:.1f} s of bag')
    print(f'  image stamps run at {cam_rate:.3f}x wall time; detection arrives {np.median(latency_ms):.1f} ms '
          f'(median) after its image stamp')
    if abs(cam_rate - 1.0) > 0.02 or abs(np.median(latency_ms)) > 1000:
        raise SystemExit(
            '\nImage stamps are not ROS arrival time. Record while landing.launch.py runs the (rebuilt)\n'
            'camera_info_sync, which re-stamps images; apriltag_ros must use /apriltag/image_restamped.')

    R_att = quat_to_matrix(att_q)
    pitch = np.degrees(np.arcsin(np.clip(-R_att[:, 2, 0], -1, 1)))
    roll = np.degrees(np.arctan2(R_att[:, 2, 1], R_att[:, 2, 2]))
    rp_range = np.array([np.ptp(pitch), np.ptp(np.unwrap(np.radians(roll)) * 180 / np.pi)])
    print(f'Attitude range in bag: pitch {rp_range[0]:.1f} deg, roll {rp_range[1]:.1f} deg')

    # --- Sweep ---
    offsets = np.arange(-args.search_ms, args.search_ms + 1e-9, args.step_ms) * 1000
    costs = np.array([pad_tilt_deg(det_stamp + int(o), att_t, att_q, R_cam_tag_z)[0] for o in offsets])
    if np.all(np.isnan(costs)):
        raise SystemExit('No offset in the search range puts detections inside the attitude data; '
                         'increase --search-ms')
    best_i = int(np.nanargmin(costs))
    best = int(offsets[best_i])
    worst = np.nanmax(costs)

    print(f'\nMean pad tilt: {costs[best_i]:.2f} deg at the best offset, {worst:.2f} deg worst in the search range')
    if best_i in (0, len(offsets) - 1):
        print('WARNING: best offset is at the edge of the search range; increase --search-ms')
    if max(rp_range) < 5.0:
        print('WARNING: the drone barely tilted, so the result is not reliable. '
              'Record again while rocking the drone over the pad.')
    elif worst - costs[best_i] < 0.5:
        print('WARNING: the pad tilt hardly depends on the offset, so the result is not reliable.')

    # Node: attitude looked up at (image stamp - camera_delay); here at (image stamp + best)
    delay = -best
    print(f'\n==> camera_delay_us:={delay}   ({delay / 1000:.1f} ms from exposure to image arrival)')
    print(f'\n  ros2 launch autonomous_landing landing.launch.py camera_delay_us:={delay}')
    if delay < 0:
        print('NOTE: a negative delay means the image arrives before it was taken: check the clocks.')

    if costs[best_i] > 2.0:
        print(f'\nNOTE: pad still looks {costs[best_i]:.1f} deg tilted at the best offset. If the pad is level, '
              'that is a camera mounting error (R_body_cam) or a bad camera calibration.')


if __name__ == '__main__':
    main()
