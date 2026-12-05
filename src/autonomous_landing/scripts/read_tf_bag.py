#!/usr/bin/env python3
"""Read /tf (and /tf_static) from ROS 2 bags.

Prints a summary of every parent->child transform found, and can dump all
transforms to CSV for plotting.

Examples:
  # Summary of every bag under rosbags/
  python3 read_tf_bag.py ~/ws_autonomous_landing/rosbags

  # One bag, only camera -> landing_pad, printed per message
  python3 read_tf_bag.py rosbags/rosbag2_2026_12_05-12_10_22 --child landing_pad --print

  # Export everything to CSV
  python3 read_tf_bag.py rosbags/rosbag2_2026_12_05-12_10_22 --csv tf.csv

Needs a sourced ROS 2 environment (rosbag2_py, rclpy, tf2_msgs).
"""

import argparse
import csv
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

TF_TOPICS = ('/tf', '/tf_static')


def find_bags(path: Path):
    """Return bag directories: path itself if it is a bag, otherwise any bag below it."""
    if (path / 'metadata.yaml').is_file():
        return [path]
    return sorted(p.parent for p in path.rglob('metadata.yaml'))


def open_bag(bag_dir: Path):
    meta = (bag_dir / 'metadata.yaml').read_text()
    storage_id = 'mcap' if 'storage_identifier: mcap' in meta else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    return reader


def quat_to_rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def read_transforms(bag_dir: Path):
    """Yield (topic, bag_time_ns, TransformStamped) for every transform in /tf and /tf_static."""
    reader = open_bag(bag_dir)
    available = {t.name for t in reader.get_all_topics_and_types()}
    topics = [t for t in TF_TOPICS if t in available]
    if not topics:
        return
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        msg = deserialize_message(data, TFMessage)
        for tf in msg.transforms:
            yield topic, t_ns, tf


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('path', type=Path, help='bag directory, or a folder containing bags')
    ap.add_argument('--parent', help='only transforms with this parent frame')
    ap.add_argument('--child', help='only transforms with this child frame')
    ap.add_argument('--print', action='store_true', help='print every transform')
    ap.add_argument('--csv', type=Path, help='write all (filtered) transforms to this CSV file')
    args = ap.parse_args()

    bags = find_bags(args.path.expanduser())
    if not bags:
        ap.error(f'no bag (metadata.yaml) found under {args.path}')

    writer = None
    if args.csv:
        csv_file = args.csv.open('w', newline='')
        writer = csv.writer(csv_file)
        writer.writerow(['bag', 'topic', 'bag_time_s', 'stamp_s', 'parent', 'child',
                         'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'roll', 'pitch', 'yaw'])

    for bag in bags:
        print(f'\n=== {bag} ===')
        stats = {}  # (topic, parent, child) -> [count, first_stamp, last_stamp, last_tf]
        t0 = None
        for topic, t_ns, tf in read_transforms(bag):
            parent, child = tf.header.frame_id, tf.child_frame_id
            if args.parent and parent != args.parent:
                continue
            if args.child and child != args.child:
                continue
            t0 = t0 if t0 is not None else t_ns
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            tr, q = tf.transform.translation, tf.transform.rotation
            rpy = quat_to_rpy(q.x, q.y, q.z, q.w)

            s = stats.setdefault((topic, parent, child), [0, stamp, stamp, None])
            s[0] += 1
            s[2] = stamp
            s[3] = (tr, rpy)

            if args.print:
                print(f'{(t_ns - t0) * 1e-9:8.3f}s {parent:>15} -> {child:<15} '
                      f'xyz=({tr.x:+.3f}, {tr.y:+.3f}, {tr.z:+.3f}) '
                      f'rpy_deg=({math.degrees(rpy[0]):+.1f}, {math.degrees(rpy[1]):+.1f}, '
                      f'{math.degrees(rpy[2]):+.1f})')
            if writer:
                writer.writerow([bag.name, topic, f'{t_ns * 1e-9:.9f}', f'{stamp:.9f}', parent, child,
                                 tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w, *rpy])

        if not stats:
            print('  no matching transforms')
            continue
        print(f'  {"topic":<11} {"parent -> child":<36} {"count":>6} {"rate_hz":>8}  last xyz (m)')
        for (topic, parent, child), (n, first, last, (tr, _)) in sorted(stats.items()):
            rate = (n - 1) / (last - first) if n > 1 and last > first else float('nan')
            print(f'  {topic:<11} {parent + " -> " + child:<36} {n:>6} {rate:>8.1f}  '
                  f'({tr.x:+.3f}, {tr.y:+.3f}, {tr.z:+.3f})')

    if writer:
        csv_file.close()
        print(f'\nCSV written to {args.csv}')


if __name__ == '__main__':
    main()
