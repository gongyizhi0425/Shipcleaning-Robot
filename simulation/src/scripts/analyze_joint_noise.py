#!/usr/bin/env python3
"""
Analyze joint state noise from real rosbag /odom_rough data to determine optimal noise parameters

python3 src/scripts/analyze_joint_noise.py rosbags/rosbag_square

"""

import sys
import numpy as np
from pathlib import Path
import rclpy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import sqlite3

def analyze_joint_states_from_odom(bag_path, wheel_radius=0.025, wheel_separation=0.15182):
    """Analyze joint state noise from /odom_rough topic using inverse kinematics"""
    
    bag_path = Path(bag_path)
    if not bag_path.exists():
        print(f"Error: {bag_path} does not exist")
        return
    
    print(f"\nAnalyzing: {bag_path.name}")
    print("=" * 80)
    print(f"Wheel radius: {wheel_radius} m")
    print(f"Wheel separation: {wheel_separation} m")
    
    # Data storage
    timestamps = []
    velocities_wheel0 = []  # right wheel
    velocities_wheel1 = []  # left wheel
    linear_velocities = []
    angular_velocities = []
    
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
    
    # Get topic info
    cursor.execute("SELECT id, name, type FROM topics WHERE name IN ('/odom_rough', '/odom')")
    topics = cursor.fetchall()
    
    if not topics:
        print("Error: No /odom_rough or /odom topic found in rosbag")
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
        
        # Extract twist data
        linear_vel = msg.twist.twist.linear.x
        angular_vel = msg.twist.twist.angular.z
        
        # Inverse kinematics: convert robot velocities to wheel velocities
        # v_left = linear - (angular * separation / 2)
        # v_right = linear + (angular * separation / 2)
        v_left = linear_vel - (angular_vel * wheel_separation / 2.0)
        v_right = linear_vel + (angular_vel * wheel_separation / 2.0)
        
        # Convert to joint velocities (rad/s)
        omega_right = v_right / wheel_radius  # wheel0
        omega_left = v_left / wheel_radius    # wheel1
        
        timestamps.append(timestamp * 1e-9)  # Convert to seconds
        velocities_wheel0.append(omega_right)
        velocities_wheel1.append(omega_left)
        linear_velocities.append(linear_vel)
        angular_velocities.append(angular_vel)
    
    conn.close()
    
    if len(timestamps) == 0:
        print("Error: No data found")
        return
    
    # Convert to numpy arrays
    timestamps = np.array(timestamps)
    timestamps = timestamps - timestamps[0]  # Start from 0
    velocities_wheel0 = np.array(velocities_wheel0)
    velocities_wheel1 = np.array(velocities_wheel1)
    linear_velocities = np.array(linear_velocities)
    angular_velocities = np.array(angular_velocities)
    
    print(f"\nData points: {len(timestamps)}")
    print(f"Duration: {timestamps[-1]:.2f} seconds")
    
    # Calculate velocity noise with moderate filtering
    # Use data with moderate velocity changes (not too smooth, not too aggressive)
    dt = np.diff(timestamps)
    vel_diff_wheel0 = np.diff(velocities_wheel0)
    vel_diff_wheel1 = np.diff(velocities_wheel1)
    
    # Filter for moderate acceleration (balance between smooth and realistic)
    threshold = 10.0  # rad/s² - moderate threshold
    
    mask_wheel0 = np.abs(vel_diff_wheel0 / dt) < threshold
    mask_wheel1 = np.abs(vel_diff_wheel1 / dt) < threshold
    
    filtered_samples_wheel0 = vel_diff_wheel0[mask_wheel0]
    filtered_samples_wheel1 = vel_diff_wheel1[mask_wheel1]
    
    # Use filtered data if enough samples, otherwise use all data
    if len(filtered_samples_wheel0) > 100:
        velocity_noise_std_wheel0 = np.std(filtered_samples_wheel0)
    else:
        velocity_noise_std_wheel0 = np.std(vel_diff_wheel0)
    
    if len(filtered_samples_wheel1) > 100:
        velocity_noise_std_wheel1 = np.std(filtered_samples_wheel1)
    else:
        velocity_noise_std_wheel1 = np.std(vel_diff_wheel1)
    
    # Position noise: Moderate estimate (between optimistic and pessimistic)
    mean_dt = np.mean(dt)
    position_noise_std_wheel0 = velocity_noise_std_wheel0 * mean_dt * 1.5
    position_noise_std_wheel1 = velocity_noise_std_wheel1 * mean_dt * 1.5
    
    # Print results
    print("\n" + "=" * 80)
    print("NOISE ANALYSIS RESULTS")
    print("=" * 80)
    
    print("\nWheel 0 (Right):")
    print(f"  Velocity std dev: {velocity_noise_std_wheel0:.6f} rad/s")
    print(f"  Position diff std dev: {position_noise_std_wheel0:.6f} rad")
    print(f"  Mean velocity: {np.mean(velocities_wheel0):.3f} rad/s")
    print(f"  Velocity range: [{np.min(velocities_wheel0):.3f}, {np.max(velocities_wheel0):.3f}] rad/s")
    
    print("\nWheel 1 (Left):")
    print(f"  Velocity std dev: {velocity_noise_std_wheel1:.6f} rad/s")
    print(f"  Position diff std dev: {position_noise_std_wheel1:.6f} rad")
    print(f"  Mean velocity: {np.mean(velocities_wheel1):.3f} rad/s")
    print(f"  Velocity range: [{np.min(velocities_wheel1):.3f}, {np.max(velocities_wheel1):.3f}] rad/s")
    
    # Average noise parameters
    velocity_noise_avg = (velocity_noise_std_wheel0 + velocity_noise_std_wheel1) / 2
    position_noise_avg = (position_noise_std_wheel0 + position_noise_std_wheel1) / 2
    
    print("\n" + "=" * 80)
    print("RECOMMENDED PARAMETERS FOR joint_state_republisher.py:")
    print("=" * 80)
    print(f"  position_noise_std: {position_noise_avg:.6f}  # rad")
    print(f"  velocity_noise_std: {velocity_noise_avg:.6f}  # rad/s")
    
    return {
        'position_noise_std': position_noise_avg,
        'velocity_noise_std': velocity_noise_avg
    }


def main():
    if len(sys.argv) < 2:
        print("Usage: python analyze_joint_noise.py <rosbag_directory> [<rosbag_directory2> ...]")
        print("\nExample:")
        print("  python src/scripts/analyze_joint_noise.py rosbags/rosbag_square")
        print("  python src/scripts/analyze_joint_noise.py rosbags/rosbag_20260110_*")
        return
    
    all_results = []
    
    for bag_path in sys.argv[1:]:
        bag_path = Path(bag_path)
        if bag_path.exists():
            result = analyze_joint_states_from_odom(bag_path)
            if result:
                all_results.append(result)
        else:
            print(f"Warning: {bag_path} does not exist, skipping...")
    
    # Calculate average over all bags
    if len(all_results) > 1:
        avg_pos = np.mean([r['position_noise_std'] for r in all_results])
        avg_vel = np.mean([r['velocity_noise_std'] for r in all_results])
        
        print("\n" + "=" * 80)
        print(f"AVERAGE OVER {len(all_results)} ROSBAGS:")
        print("=" * 80)
        print(f"  position_noise_std: {avg_pos:.6f}  # rad")
        print(f"  velocity_noise_std: {avg_vel:.6f}  # rad/s")


if __name__ == '__main__':
    main()
