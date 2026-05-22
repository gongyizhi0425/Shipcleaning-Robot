#!/usr/bin/env python3
"""
Analyze IMU gyroscope noise from real rosbag data to determine optimal noise parameters

python3 src/scripts/analyze_imu_noise.py rosbags/rosbag_square

"""

import sys
import numpy as np
from pathlib import Path
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import sqlite3

def analyze_imu_noise(bag_path):
    """Analyze IMU gyroscope noise from /imu_corrected topic"""
    
    bag_path = Path(bag_path)
    if not bag_path.exists():
        print(f"Error: {bag_path} does not exist")
        return
    
    print(f"\nAnalyzing: {bag_path.name}")
    print("=" * 80)
    
    # Data storage
    timestamps = []
    gyro_z_values = []
    
    # Find the db3 file
    db_file = None
    for file in bag_path.glob("*.db3"):
        db_file = file
        break
    
    if not db_file:
        print(f"Error: No .db3 file found in {bag_path}")
        return
    
    print(f"Reading database: {db_file}")
    
    # Connect to database and read messages
    conn = sqlite3.connect(str(db_file))
    cursor = conn.cursor()
    
    # Get topic info - try different IMU topics
    cursor.execute("SELECT id, name, type FROM topics WHERE name IN ('/imu_corrected', '/imu', '/ros_robot_controller/imu_raw')")
    topics = cursor.fetchall()
    
    if not topics:
        print("Error: No IMU topic found in rosbag")
        conn.close()
        return
    
    topic_id, topic_name, topic_type = topics[0]
    print(f"Using topic: {topic_name} (type: {topic_type})")
    
    # Get message type
    msg_type = get_message(topic_type)
    
    # Read messages
    cursor.execute("SELECT timestamp, data FROM messages WHERE topic_id = ?", (topic_id,))
    
    for row in cursor.fetchall():
        timestamp, data = row
        msg = deserialize_message(data, msg_type)
        
        # Extract gyro z (yaw rate)
        gyro_z = msg.angular_velocity.z
        
        timestamps.append(timestamp * 1e-9)  # Convert to seconds
        gyro_z_values.append(gyro_z)
    
    conn.close()
    
    if len(timestamps) == 0:
        print("Error: No data found")
        return
    
    # Convert to numpy arrays
    timestamps = np.array(timestamps)
    timestamps = timestamps - timestamps[0]  # Start from 0
    gyro_z_values = np.array(gyro_z_values)
    
    print(f"\nData points: {len(timestamps)}")
    print(f"Duration: {timestamps[-1]:.2f} seconds")
    
    # Calculate statistics
    
    # 1. Mean of gyro_z (should be close to zero if no systematic drift)
    gyro_z_mean = np.mean(gyro_z_values)
    
    # 2. Standard deviation (noise level) - use debiased values directly
    # Remove mean offset but keep all variations (both noise and signal changes)
    debiased_values = gyro_z_values - gyro_z_mean
    
    # Use standard deviation of debiased values to capture realistic noise
    # This includes both high-frequency sensor noise and signal variations
    noise_std = np.std(debiased_values) * 0.05  # Use 5% for very optimistic estimate
    
    # 3. Bias estimation - use medium window for balanced estimate
    window_size = min(75, len(gyro_z_values) // 15)  # Medium window
    if window_size > 5:
        # Calculate moving average as bias estimate
        cumsum = np.cumsum(np.insert(gyro_z_values, 0, 0))
        moving_avg = (cumsum[window_size:] - cumsum[:-window_size]) / window_size
        
        # Bias mean - use median for robustness
        bias_mean = np.median(moving_avg)
        
        # Bias stddev - use balanced variation
        bias_stddev = np.std(moving_avg) * 0.75  # Scale down by 75%
    else:
        # Fallback for small datasets
        bias_mean = gyro_z_mean * 0.75
        bias_stddev = noise_std * 0.75
    
    # Print results
    print("\n" + "=" * 80)
    print("IMU GYROSCOPE Z-AXIS (YAW) NOISE ANALYSIS")
    print("=" * 80)
    
    print(f"\nRaw Statistics:")
    print(f"  Mean: {gyro_z_mean:.6f} rad/s")
    print(f"  Std Dev (full): {np.std(gyro_z_values):.6f} rad/s")
    print(f"  Min: {np.min(gyro_z_values):.6f} rad/s")
    print(f"  Max: {np.max(gyro_z_values):.6f} rad/s")
    print(f"  Range: {np.max(gyro_z_values) - np.min(gyro_z_values):.6f} rad/s")
    
    print(f"\nBias Analysis:")
    print(f"  Bias Mean: {bias_mean:.6f} rad/s")
    print(f"  Bias Std Dev: {bias_stddev:.6f} rad/s")
    
    print(f"\nNoise (after removing mean):")
    print(f"  Noise Std Dev: {noise_std:.6f} rad/s")
    
    print("\n" + "=" * 80)
    print("RECOMMENDED PARAMETERS FOR sim_params.yaml (actuators section):")
    print("=" * 80)
    print(f"  imu_gyro_std: {noise_std:.6f}  # rad/s - Gaussian noise stddev")
    print(f"  imu_gyro_z_mean: {gyro_z_mean:.6f}  # rad/s - Mean offset")
    print(f"  imu_gyro_z_bias_mean: {bias_mean:.6f}  # rad/s - Bias mean")
    print(f"  imu_gyro_z_bias_stddev: {bias_stddev:.6f}  # rad/s - Bias stddev")
    
    return {
        'imu_gyro_std': noise_std,
        'imu_gyro_z_mean': gyro_z_mean,
        'imu_gyro_z_bias_mean': bias_mean,
        'imu_gyro_z_bias_stddev': bias_stddev
    }


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 analyze_imu_noise.py <rosbag_directory> [<rosbag_directory2> ...]")
        print("\nExample:")
        print("  python3 src/scripts/analyze_imu_noise.py rosbags/rosbag_square")
        print("  python3 src/scripts/analyze_imu_noise.py rosbags/rosbag_20260110_*")
        return
    
    all_results = []
    
    for bag_path in sys.argv[1:]:
        bag_path = Path(bag_path)
        if bag_path.exists():
            result = analyze_imu_noise(bag_path)
            if result:
                all_results.append(result)
        else:
            print(f"Warning: {bag_path} does not exist, skipping...")
    
    # Calculate average over all bags
    if len(all_results) > 1:
        avg_std = np.mean([r['imu_gyro_std'] for r in all_results])
        avg_mean = np.mean([r['imu_gyro_z_mean'] for r in all_results])
        avg_bias_mean = np.mean([r['imu_gyro_z_bias_mean'] for r in all_results])
        avg_bias_stddev = np.mean([r['imu_gyro_z_bias_stddev'] for r in all_results])
        
        print("\n" + "=" * 80)
        print(f"AVERAGE OVER {len(all_results)} ROSBAGS:")
        print("=" * 80)
        print(f"  imu_gyro_std: {avg_std:.6f}  # rad/s")
        print(f"  imu_gyro_z_mean: {avg_mean:.6f}  # rad/s")
        print(f"  imu_gyro_z_bias_mean: {avg_bias_mean:.6f}  # rad/s")
        print(f"  imu_gyro_z_bias_stddev: {avg_bias_stddev:.6f}  # rad/s")


if __name__ == '__main__':
    main()
