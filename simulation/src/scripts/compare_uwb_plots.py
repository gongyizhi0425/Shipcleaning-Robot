#!/usr/bin/env python3
"""
compare_uwb_plots.py

Plot and compare UWB pose data from two rosbags:
- First rosbag: /uwb_pose_smoothed (labeled as "uwb_pose")
- Second rosbag: /uwb_pose (labeled as "simulation")

Usage:
    python3 src/scripts/compare_uwb_plots.py rosbags/rosbag_square rosbags/rosbag_20260120_030746_smoothed
Example:
    python3 compare_uwb_plots.py /root/ros2_ws/rosbags/rosbag_square /root/ros2_ws/rosbags/rosbag_20260110_135309_smoothed
"""

import sys
import argparse
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from typing import List, Tuple

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry


def read_uwb_poses(bag_path: str, topic: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Read UWB pose data from rosbag.
    
    Args:
        bag_path: Path to rosbag directory
        topic: Topic name to read
        
    Returns:
        timestamps (seconds), x positions, y positions
    """
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )
    
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)
    
    # Get message type
    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}
    
    if topic not in type_map:
        print(f"Warning: Topic '{topic}' not found in bag {bag_path}")
        print(f"Available topics: {list(type_map.keys())}")
        return np.array([]), np.array([]), np.array([])
    
    msg_type = get_message(type_map[topic])
    
    timestamps = []
    x_positions = []
    z_positions = []
    
    while reader.has_next():
        topic_name, data, stamp = reader.read_next()
        
        if topic_name == topic:
            msg = deserialize_message(data, msg_type)
            
            # Convert nanoseconds to seconds
            t = stamp * 1e-9
            
            # Extract position
            x = msg.pose.pose.position.x
            z = msg.pose.pose.position.z
            
            timestamps.append(t)
            x_positions.append(x)
            z_positions.append(z)
    
    # Convert to numpy arrays and make timestamps relative
    timestamps = np.array(timestamps)
    if len(timestamps) > 0:
        timestamps = timestamps - timestamps[0]
    
    x_positions = np.array(x_positions)
    z_positions = np.array(z_positions)
    
    print(f"Read {len(timestamps)} poses from topic '{topic}'")
    
    return timestamps, x_positions, z_positions


def read_odometry(bag_path: str, topic: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Read Odometry data from rosbag.
    
    Args:
        bag_path: Path to rosbag directory
        topic: Topic name to read
        
    Returns:
        timestamps (seconds), x positions, y positions
    """
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )
    
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)
    
    # Get message type
    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}
    
    if topic not in type_map:
        print(f"Warning: Topic '{topic}' not found in bag {bag_path}")
        print(f"Available topics: {list(type_map.keys())}")
        return np.array([]), np.array([]), np.array([])
    
    msg_type = get_message(type_map[topic])
    
    timestamps = []
    x_positions = []
    z_positions = []
    
    while reader.has_next():
        topic_name, data, stamp = reader.read_next()
        
        if topic_name == topic:
            msg = deserialize_message(data, msg_type)
            
            # Convert nanoseconds to seconds
            t = stamp * 1e-9
            
            # Extract position
            x = msg.pose.pose.position.x
            z = msg.pose.pose.position.z
            
            timestamps.append(t)
            x_positions.append(x)
            z_positions.append(z)
    
    # Convert to numpy arrays and make timestamps relative
    timestamps = np.array(timestamps)
    if len(timestamps) > 0:
        timestamps = timestamps - timestamps[0]
    
    x_positions = np.array(x_positions)
    z_positions = np.array(z_positions)
    
    print(f"Read {len(timestamps)} poses from topic '{topic}'")
    
    return timestamps, x_positions, z_positions

def compute_trajectory_yaw_offset(real_x: np.ndarray, real_y: np.ndarray, 
                                   sim_x: np.ndarray, sim_y: np.ndarray) -> float:
    """
    Compute yaw offset between trajectories based on initial movement direction.
    
    Args:
        real_x, real_y: Real trajectory positions
        sim_x, sim_y: Simulation trajectory positions
        
    Returns:
        Yaw offset in radians to align simulation to real trajectory
    """
    # Use first 10% of trajectory or at least 5 points to determine direction
    n_points = max(50, min(len(real_x) // 10, len(sim_x) // 10))
    
    if n_points < 2:
        return 0.0
    
    # Compute average direction vector for real trajectory
    real_dx = np.mean(np.diff(real_x[:n_points]))
    real_dz = np.mean(np.diff(real_z[:n_points]))
    real_angle = np.arctan2(real_dz, real_dx)
    
    # Compute average direction vector for simulation trajectory
    sim_dx = np.mean(np.diff(sim_x[:n_points]))
    sim_dz = np.mean(np.diff(sim_z[:n_points]))
    sim_angle = np.arctan2(sim_dz, sim_dx)
    
    # Compute offset
    offset = real_angle - sim_angle
    
    # Normalize to [-pi, pi]
    offset = np.arctan2(np.sin(offset), np.cos(offset))
    
    return offset


def plot_comparison(real_data: Tuple, sim_data: Tuple, odom_data: Tuple = None, output_dir: str = None, filename: str = None):
    """
    Plot comparison of real and simulated UWB poses, plus odometry.
    
    Args:
        real_data: (timestamps, x, y) from real rosbag
        sim_data: (timestamps, x, y) from simulation rosbag
        odom_data: (timestamps, x, y) from odometry (optional)
        output_dir: Directory to save figure
        filename: Optional filename (auto-generated if None)
    """
    real_t, real_x, real_z = real_data
    sim_t, sim_x, sim_z = sim_data
    
    if odom_data is not None:
        odom_t, odom_x, odom_z = odom_data
    else:
        odom_x, odom_z = np.array([]), np.array([])
    
    # Align trajectories: first translate, then rotate
    if len(real_x) > 0 and len(sim_x) > 0:
        # Step 1: Translate simulation to match real start point
        offset_x = real_x[0] - sim_x[0]
        offset_z = real_z[0] - sim_z[0]
        sim_x_translated = sim_x + offset_x
        sim_z_translated = sim_z + offset_z
        
        # Step 2: Apply manual rotation angle of 3 radians
        rotation_angle = 5.14  # Manual rotation in radians
        print(f"\nManual rotation angle: {np.degrees(rotation_angle):.2f} degrees ({rotation_angle} radians)")
        
        # Step 3: Rotate simulation trajectory around start point
        cos_angle = np.cos(rotation_angle)
        sin_angle = np.sin(rotation_angle)
        
        # Center coordinates at start point
        sim_x_centered = sim_x_translated - real_x[0]
        sim_z_centered = sim_z_translated - real_z[0]
        
        # Apply rotation
        sim_x_rotated = cos_angle * sim_x_centered - sin_angle * sim_z_centered
        sim_z_rotated = sin_angle * sim_x_centered + cos_angle * sim_z_centered
        
        # Translate back
        sim_x = sim_x_rotated + real_x[0]
        sim_z = sim_z_rotated + real_z[0]
    
    # Align odometry using same transformation
    if len(odom_x) > 0 and len(real_x) > 0:
        # Step 1: Translate to match real start
        offset_x_odom = real_x[0] - odom_x[0]
        offset_z_odom = real_z[0] - odom_z[0]
        odom_x_translated = odom_x + offset_x_odom
        odom_z_translated = odom_z + offset_z_odom
        
        # Step 2: Use same rotation angle as simulation
        if 'rotation_angle' in locals():
            cos_angle = np.cos(rotation_angle)
            sin_angle = np.sin(rotation_angle)
            
            # Center at start point
            odom_x_centered = odom_x_translated - real_x[0]
            odom_z_centered = odom_z_translated - real_z[0]
            
            # Apply rotation
            odom_x_rotated = cos_angle * odom_x_centered - sin_angle * odom_z_centered
            odom_z_rotated = sin_angle * odom_x_centered + cos_angle * odom_z_centered
            
            # Translate back
            odom_x = odom_x_rotated + real_x[0]
            odom_z = odom_z_rotated + real_z[0]
        else:
            odom_x = odom_x_translated
            odom_z = odom_z_translated
    
    # Create simple figure with single plot
    fig, ax = plt.subplots(figsize=(10, 8))
    
    # Plot 2D Trajectory
    if len(real_x) > 0:
        ax.plot(real_x, real_z, 'b-', linewidth=2, label='uwb_pose', alpha=0.7)
    
    if len(sim_x) > 0:
        ax.plot(sim_x, sim_z, 'r--', linewidth=2, label='simulation (aligned)', alpha=0.7)
    
    if len(odom_x) > 0:
        ax.plot(odom_x, odom_z, 'g-.', linewidth=2, label='odometry/filtered sim (aligned)', alpha=0.7)
    
    ax.set_xlabel('X Position [m]', fontsize=12)
    ax.set_ylabel('Z Position [m]', fontsize=12)
    ax.set_title('Trajectory Comparison (Rotation-Aligned)', fontsize=14, fontweight='bold')
    ax.legend(loc='best', fontsize=12)
    ax.grid(True, alpha=0.3)
    ax.axis('equal')
    
    plt.tight_layout()
    
    # Save or show
    if output_dir:
        from datetime import datetime
        import os
        
        # Create output directory if it doesn't exist
        os.makedirs(output_dir, exist_ok=True)
        
        # Generate filename if not provided
        if filename is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"uwb_comparison_{timestamp}.png"
        
        output_path = os.path.join(output_dir, filename)
        plt.savefig(output_path, dpi=300, bbox_inches='tight')
        print(f"Figure saved to: {output_path}")
    else:
        plt.show()


def main():
    parser = argparse.ArgumentParser(
        description='Compare UWB pose data from two rosbags'
    )
    parser.add_argument(
        'real_bag',
        type=str,
        help='Path to real rosbag (with /uwb_pose_smoothed)'
    )
    parser.add_argument(
        'sim_bag',
        type=str,
        help='Path to simulation rosbag (with /uwb_pose)'
    )
    parser.add_argument(
        '--real-topic',
        type=str,
        default='/uwb_pose_smoothed',
        help='Topic name in real bag (default: /uwb_pose_smoothed)'
    )
    parser.add_argument(
        '--sim-topic',
        type=str,
        default='/uwb_pose',
        help='Topic name in simulation bag (default: /uwb_pose)'
    )
    parser.add_argument(
        '-o', '--output',
        type=str,
        default='/root/ros2_ws/figures/compare_uwb_pos',
        help='Output directory for plot (default: /root/ros2_ws/figures/compare_uwb_pos)'
    )
    
    args = parser.parse_args()
    
    # Check if bags exist
    if not Path(args.real_bag).exists():
        print(f"Error: Real bag path does not exist: {args.real_bag}")
        sys.exit(1)
    
    if not Path(args.sim_bag).exists():
        print(f"Error: Simulation bag path does not exist: {args.sim_bag}")
        sys.exit(1)
    
    print("="*70)
    print("UWB Pose Comparison Tool")
    print("="*70)
    print(f"Real bag: {args.real_bag}")
    print(f"  Topic: {args.real_topic}")
    print(f"Simulation bag: {args.sim_bag}")
    print(f"  Topic: {args.sim_topic}")
    print("="*70)
    
    # Read data
    print("\nReading real data...")
    real_data = read_uwb_poses(args.real_bag, args.real_topic)
    
    print("\nReading simulation data...")
    sim_data = read_uwb_poses(args.sim_bag, args.sim_topic)
    
    print("\nReading odometry data...")
    odom_data = read_odometry(args.sim_bag, '/odometry/filtered')
    
    # Plot
    print("\nGenerating plots...")
    
    # Extract bag names for filename
    real_bag_name = Path(args.real_bag).name
    sim_bag_name = Path(args.sim_bag).name
    filename = f"comparison_{real_bag_name}_vs_{sim_bag_name}.png"
    
    plot_comparison(real_data, sim_data, odom_data, args.output, filename)
    
    print("\nDone!")


if __name__ == '__main__':
    main()
