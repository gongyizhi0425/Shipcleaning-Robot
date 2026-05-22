#!/usr/bin/env python3
# Plot yaw rate from /imu_corrected topic over time
# Usage: python3 src/scripts/plot_imu_yaw.py rosbags/rosbag_20260110_153620 rosbags/rosbag_eight

import rosbag2_py
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
import sys
import os
import math
import numpy as np

def quaternion_to_yaw(x, y, z, w):
    """Convert quaternion to yaw angle in radians"""
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return yaw

def find_first_peak(data, threshold_percentile=90):
    """Find the highest peak within 3s of the first significant peak"""
    data_array = np.array(data)
    threshold = np.percentile(np.abs(data_array), threshold_percentile)
    
    # Find indices where value is above threshold
    above_threshold = np.where(np.abs(data_array) > threshold)[0]
    
    if len(above_threshold) > 0:
        return above_threshold[0]
    return 0

def find_peak_with_timestamps(yaw_rate_values, timestamps, window_seconds=1.0):
    """Find the highest peak (positive or negative) within window_seconds of the first significant peak"""
    yaw_rate = np.array(yaw_rate_values)
    times = np.array(timestamps)
    
    # Find first significant peak (allow smaller peaks)
    threshold = np.percentile(np.abs(yaw_rate), 99)  # 90% instead of 98% for smaller peaks
    above_threshold = np.where(np.abs(yaw_rate) > threshold)[0]
    
    if len(above_threshold) == 0:
        # Fallback: global maximum (absolute)
        max_idx = np.argmax(np.abs(yaw_rate))
        return times[max_idx], max_idx
    
    first_peak_idx = above_threshold[0]
    first_peak_time = times[first_peak_idx]
    
    # Define window: window_seconds after first peak
    window_start_time = first_peak_time
    window_end_time = first_peak_time + window_seconds
    
    # Find all indices in this time window
    window_mask = (times >= window_start_time) & (times <= window_end_time)
    window_indices = np.where(window_mask)[0]
    
    if len(window_indices) == 0:
        return first_peak_time, first_peak_idx
    
    # Find maximum in window (considers both positive and negative peaks)
    window_yaw_rate = np.abs(yaw_rate[window_indices])
    max_in_window_idx = window_indices[np.argmax(window_yaw_rate)]
    max_in_window_time = times[max_in_window_idx]
    
    return max_in_window_time, max_in_window_idx

def plot_imu_yaw(bag_directories):
    """Plot yaw and yaw rate from multiple rosbag directories"""
    
    # Import IMU message type
    from sensor_msgs.msg import Imu
    
    # Colors for different rosbags
    colors = ['b-', 'r-', 'g-', 'm-', 'c-', 'y-']
    
    # Collect all data
    all_data = []
    
    for idx, bag_directory in enumerate(bag_directories):
        print(f"\nProcessing rosbag {idx+1}/{len(bag_directories)}: {bag_directory}")
        
        # Initialize reader
        storage_options = rosbag2_py.StorageOptions(
            uri=bag_directory,
            storage_id='sqlite3'
        )
        
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr'
        )
        
        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)
        
        # Filter topic
        storage_filter = rosbag2_py.StorageFilter()
        storage_filter.topics = ['/imu_corrected']
        reader.set_filter(storage_filter)
        
        # Collect data
        timestamps = []
        yaw_rate_values = []
        
        start_time = None
        
        while reader.has_next():
            (topic, data, timestamp) = reader.read_next()
            
            if topic == '/imu_corrected':
                msg = deserialize_message(data, Imu)
                
                # Set start time
                if start_time is None:
                    start_time = timestamp
                
                # Relative time in seconds
                time_sec = (timestamp - start_time) / 1e9
                
                # Extract yaw rate (angular velocity around z-axis)
                yaw_rate = msg.angular_velocity.z
                
                timestamps.append(time_sec)
                yaw_rate_values.append(math.degrees(yaw_rate))  # Convert to deg/s
        
        print(f"Found {len(timestamps)} IMU messages")
        
        if len(timestamps) == 0:
            print(f"Warning: No data found in /imu_corrected topic for {bag_directory}")
            continue
        
        # Save data
        bag_name = os.path.basename(bag_directory)
        
        # Choose color based on bag name
        if 'square' in bag_name.lower() or 'eight' in bag_name.lower():
            color = 'b-'  # Blue for rosbag_square and rosbag_eight
        else:
            color = 'r-'  # Red for other rosbags
        
        all_data.append({
            'name': bag_name,
            'timestamps': timestamps,
            'yaw_rate_values': yaw_rate_values,
            'color': color
        })
    
    if len(all_data) == 0:
        print("No data to plot!")
        return
    
    # Find first peak in each dataset, then highest value in 1s window
    peak_times = []
    for data in all_data:
        peak_time, peak_idx = find_peak_with_timestamps(
            data['yaw_rate_values'], 
            data['timestamps'], 
            window_seconds=1.0
        )
        peak_times.append(peak_time)
        print(f"{data['name']}: Peak at {peak_time:.2f}s (index {peak_idx})")
    
    # Reference peak time (from first rosbag)
    reference_peak_time = peak_times[0]
    
    # Create single plot
    fig, ax = plt.subplots(1, 1, figsize=(14, 6))
    
    # Plot data with peak alignment
    for idx, data in enumerate(all_data):
        # Calculate time offset to align peaks
        time_offset = peak_times[idx] - reference_peak_time
        
        # Adjust timestamps
        aligned_timestamps = [t - time_offset for t in data['timestamps']]
        
        # Plot yaw rate
        ax.plot(aligned_timestamps, data['yaw_rate_values'], data['color'], 
                linewidth=1.5, alpha=0.8, label=data['name'])
    
    # Plot settings
    ax.set_xlabel('Time [s]', fontsize=12)
    ax.set_ylabel('Yaw Rate [deg/s]', fontsize=12)
    ax.set_title('Yaw Rate from /imu_corrected', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=10)
    
    # Optimize layout
    plt.tight_layout()
    
    # Save
    target_dir = '/root/ros2_ws/figures/imu'
    os.makedirs(target_dir, exist_ok=True)
    
    # Create filename from all bag names
    bag_names = [os.path.basename(bag) for bag in bag_directories]
    filename = '_'.join(bag_names[:3])  # Max 3 names for filename
    if len(bag_names) > 3:
        filename += '_etc'
    output_file = os.path.join(target_dir, f'{filename}_yaw_rate.png')
    
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"\nPlot saved as: {output_file}")
    
    # Display
    plt.show()

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: python3 src/scripts/plot_imu_yaw.py <rosbag_directory1> [rosbag_directory2] ...")
        print("Example: python3 src/scripts/plot_imu_yaw.py rosbags/rosbag_20260110_094745 rosbags/rosbag_square")
        sys.exit(1)
    
    bag_paths = sys.argv[1:]
    
    # Create full paths if relative paths provided
    full_paths = []
    for bag_path in bag_paths:
        if not os.path.isabs(bag_path):
            bag_path = os.path.join(os.getcwd(), bag_path)
        
        if not os.path.exists(bag_path):
            print(f"Error: Directory {bag_path} does not exist")
            sys.exit(1)
        
        full_paths.append(bag_path)
    
    plot_imu_yaw(full_paths)
