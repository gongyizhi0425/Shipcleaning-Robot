#!/usr/bin/env python3
"""Plot /imu_corrected and /odom_rough yaw (twist.angular.z) on the same time axis.
Usage: python3 src/scripts/plot_imu_and_odom_yaw.py rosbags/yaw_test2 [--imu-shift 0.1]
"""

import os
import sys
import math
import argparse
import numpy as np
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message


def read_topic_from_bag(bag_directory, topic_name, msg_type, extract_fn):
    storage_options = rosbag2_py.StorageOptions(uri=bag_directory, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)
    storage_filter = rosbag2_py.StorageFilter()
    storage_filter.topics = [topic_name]
    reader.set_filter(storage_filter)

    timestamps = []
    values = []
    start_time = None

    while reader.has_next():
        (topic, data, timestamp) = reader.read_next()
        if topic != topic_name:
            continue
        msg = deserialize_message(data, msg_type)
        if start_time is None:
            start_time = timestamp
        t = (timestamp - start_time) / 1e9
        v = extract_fn(msg)
        timestamps.append(t)
        values.append(v)

    return np.array(timestamps), np.array(values)


def find_alignment_time(values, times, percentile=99, window_s=0.1):
    if len(values) == 0:
        return None
    arr = np.abs(values)
    thresh = np.percentile(arr, percentile)
    idxs = np.where(arr > thresh)[0]
    if len(idxs) == 0:
        return times[np.argmax(arr)]
    first = idxs[0]
    # search within window after first
    end_time = times[first] + window_s
    mask = (times >= times[first]) & (times <= end_time)
    if not np.any(mask):
        return times[first]
    sub = np.argmax(arr[mask])
    return times[np.where(mask)[0][sub]]


def moving_average(data, window_size):
    if len(data) < window_size:
        return data
    cumsum = np.cumsum(np.insert(data, 0, 0))
    return (cumsum[window_size:] - cumsum[:-window_size]) / window_size


def plot_combined(bag_dirs, imu_shift=0.0):
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry

    fig, ax = plt.subplots(1, 1, figsize=(12, 6))

    colors = ['b', 'r', 'g', 'm', 'c', 'y']

    all_sets = []

    for i, bag in enumerate(bag_dirs):
        imu_t, imu_v = read_topic_from_bag(bag, '/imu_corrected', Imu, lambda m: math.degrees(m.angular_velocity.z))
        odo_t, odo_v = read_topic_from_bag(bag, '/odom_rough', Odometry, lambda m: math.degrees(m.twist.twist.angular.z))

        if len(imu_t) == 0 and len(odo_t) == 0:
            print(f"No imu or odom data in {bag}")
            continue

        # choose alignment reference: prefer the strongest peak across IMU and ODOM
        ref_time_imu = find_alignment_time(imu_v, imu_t) if len(imu_t) else None
        ref_time_odo = find_alignment_time(odo_v, odo_t) if len(odo_t) else None

        if ref_time_imu is None and ref_time_odo is None:
            ref_time = 0.0
        elif ref_time_imu is None:
            ref_time = ref_time_odo
        elif ref_time_odo is None:
            ref_time = ref_time_imu
        else:
            imu_peak_amp = np.max(np.abs(imu_v)) if len(imu_v) else 0.0
            odo_peak_amp = np.max(np.abs(odo_v)) if len(odo_v) else 0.0
            ref_time = ref_time_imu if imu_peak_amp >= odo_peak_amp else ref_time_odo

        # Apply moving average and ensure timestamps match values
        if len(imu_v) >= 100:
            imu_v = moving_average(imu_v, 100)
            imu_t = imu_t[:len(imu_v)]
        if len(odo_v) >= 100:
            odo_v = moving_average(odo_v, 100)
            odo_t = odo_t[:len(odo_v)]

        all_sets.append({
            'name': os.path.basename(bag),
            'imu_t': imu_t - ref_time + imu_shift if len(imu_t) else np.array([]),
            'imu_v': imu_v,
            'odo_t': odo_t - ref_time if len(odo_t) else np.array([]),
            'odo_v': odo_v,
            'color': colors[i % len(colors)]
        })

    if len(all_sets) == 0:
        print('No data to plot')
        return

    for s in all_sets:
        if s['imu_t'].size:
            ax.plot(s['imu_t'], s['imu_v'], linestyle='-', color='r', alpha=0.8, label=f"{s['name']} IMU (Moving Avg)")
        if s['odo_t'].size:
            ax.plot(s['odo_t'], s['odo_v'], linestyle='--', color=s['color'], alpha=0.9, label=f"{s['name']} ODOM (Moving Avg)")

    ax.set_xlabel('Time [s] (aligned)')
    ax.set_ylabel('Yaw rate [deg/s]')
    ax.set_title('IMU / ODOM_ROUGH Yaw Rate (twist.angular.z) - Moving Average')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=9)
    plt.tight_layout()

    outdir = os.path.join(os.getcwd(), 'figures', 'imu_vs_odom')
    os.makedirs(outdir, exist_ok=True)
    fname = '_'.join([os.path.basename(b) for b in bag_dirs[:3]]) + '_combined_yaw_moving_avg.png'
    outpath = os.path.join(outdir, fname)
    plt.savefig(outpath, dpi=200, bbox_inches='tight')
    print(f'Saved plot to {outpath}')
    plt.show()


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print('Usage: python3 src/scripts/plot_imu_and_odom_yaw.py <rosbag_dir1> [rosbag_dir2 ...]')
        sys.exit(1)

    parser = argparse.ArgumentParser(description='Plot IMU and ODOM yaw aligned')
    parser.add_argument('bags', nargs='+', help='rosbag directory paths')
    parser.add_argument('--imu-shift', type=float, default=0.0, help='time shift to apply to IMU traces (s). Positive moves IMU right')
    args = parser.parse_args()

    paths = []
    for p in args.bags:
        if not os.path.isabs(p):
            p = os.path.join(os.getcwd(), p)
        if not os.path.exists(p):
            print(f'Error: {p} not found')
            sys.exit(1)
        paths.append(p)

    plot_combined(paths, imu_shift=args.imu_shift)
