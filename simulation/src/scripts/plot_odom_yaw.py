#!/usr/bin/env python3
# Plot yaw rate from /odom_rough topic over time
# Usage: python3 src/scripts/plot_odom_yaw.py rosbags/rosbag_square rosbags/rosbag_20260119_235904_smoothed

import rosbag2_py
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
import sys
import os
import math
import numpy as np

def find_first_peak(data, threshold_percentile=95):
    """Find the time index of the first significant peak"""
    data_array = np.array(data)
    threshold = np.percentile(np.abs(data_array), threshold_percentile)
    
    # Find indices where value is above threshold
    above_threshold = np.where(np.abs(data_array) > threshold)[0]
    
    if len(above_threshold) > 0:
        return above_threshold[0]
    return 0

def find_peak_in_window(data, timestamps, window_seconds=2.0, threshold_percentile=85):
    """Find highest peak within window after first significant peak"""
    data_array = np.array(data)
    times = np.array(timestamps)
    
    # Find first significant peak
    threshold = np.percentile(np.abs(data_array), threshold_percentile)
    above_threshold = np.where(np.abs(data_array) > threshold)[0]
    
    if len(above_threshold) == 0:
        # Fallback: global maximum
        max_idx = np.argmax(np.abs(data_array))
        return times[max_idx]
    
    first_peak_idx = above_threshold[0]
    first_peak_time = times[first_peak_idx]
    
    # Define window
    window_start = max(0, first_peak_time - 0.5)
    window_end = first_peak_time + window_seconds
    
    # Find indices in window
    window_mask = (times >= window_start) & (times <= window_end)
    window_indices = np.where(window_mask)[0]
    
    if len(window_indices) == 0:
        return first_peak_time
    
    # Find highest peak (absolute value) in window
    window_data = np.abs(data_array[window_indices])
    max_in_window_idx = window_indices[np.argmax(window_data)]
    
    return times[max_in_window_idx]

def plot_odom_yaw_rate(bag_directories):
    """Plot yaw rate from multiple rosbag directories"""
    
    # Import Odometry message type
    from nav_msgs.msg import Odometry
    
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
        storage_filter.topics = ['/odom_rough']
        reader.set_filter(storage_filter)
        
        # Collect data
        timestamps = []
        yaw_rate_values = []
        linear_x_values = []
        
        start_time = None
        
        while reader.has_next():
            (topic, data, timestamp) = reader.read_next()
            
            if topic == '/odom_rough':
                msg = deserialize_message(data, Odometry)
                
                # Set start time
                if start_time is None:
                    start_time = timestamp
                
                # Relative time in seconds
                time_sec = (timestamp - start_time) / 1e9
                
                # Extract yaw rate (twist angular z)
                yaw_rate = msg.twist.twist.angular.z
                
                # Linear velocity in x direction
                linear_x = msg.twist.twist.linear.x
                
                timestamps.append(time_sec)
                yaw_rate_values.append(math.degrees(yaw_rate))  # Convert to deg/s
                linear_x_values.append(linear_x)  # In m/s
        
        print(f"Found {len(timestamps)} messages in /odom_rough")
        
        if len(timestamps) == 0:
            print(f"Warning: No data found in /odom_rough topic for {bag_directory}")
            continue
        
        # Save data
        bag_name = os.path.basename(bag_directory)
        all_data.append({
            'name': bag_name,
            'timestamps': timestamps,
            'yaw_rates': yaw_rate_values,
            'linear_x': linear_x_values,
            'color': colors[idx % len(colors)]
        })
    
    if len(all_data) == 0:
        print("No data to plot!")
        return
    
    # Find peak in each dataset for alignment
    peak_times = []
    print(f"\nAligning based on peaks:")
    for data in all_data:
        peak_time = find_peak_in_window(
            data['yaw_rates'],
            data['timestamps'],
            window_seconds=2.0,
            threshold_percentile=85
        )
        peak_times.append(peak_time)
        print(f"{data['name']}: Peak at {peak_time:.2f}s")
    
    # Calculate offsets relative to first dataset
    reference_peak_time = peak_times[0]
    time_offsets = [peak_time - reference_peak_time for peak_time in peak_times]
    
    # Create plot with two subplots
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 10), sharex=True)
    
    # Plot data with peak-based alignment
    for idx, data in enumerate(all_data):
        # Adjust timestamps with calculated offset
        aligned_timestamps = [t - time_offsets[idx] for t in data['timestamps']]
        
        # Subplot 1: Yaw rate
        ax1.plot(aligned_timestamps, data['yaw_rates'], data['color'], 
                linewidth=1.5, alpha=0.8, label=data['name'])
        
        # Subplot 2: Linear velocity
        ax2.plot(aligned_timestamps, data['linear_x'], data['color'], 
                linewidth=1.5, alpha=0.8, label=data['name'])
    
    # Plot settings for yaw rate
    ax1.set_ylabel('Yaw Rate [deg/s]', fontsize=12)
    ax1.set_title('Yaw Rate from /odom_rough', fontsize=14, fontweight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=10)
    
    # Plot settings for linear velocity
    ax2.set_xlabel('Time [s]', fontsize=12)
    ax2.set_ylabel('Velocity [m/s]', fontsize=12)
    ax2.set_title('Forward Velocity from /odom_rough', fontsize=14, fontweight='bold')
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=10)
    
    # Optimize layout
    plt.tight_layout()
    
    # Save
    target_dir = '/root/ros2_ws/figures/odom_rough'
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
        print("Usage: python3 src/scripts/plot_odom_yaw.py <rosbag_directory1> [rosbag_directory2] ...")
        print("Example: python3 src/scripts/plot_odom_yaw.py rosbags/rosbag_square rosbags/rosbag_20260110_101027")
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
    
    plot_odom_yaw_rate(full_paths)
