# This script reads ROS2 bag files containing uwb_pose and odometry data
# python3 src/scripts/pos_plotter.py /root/ros2_ws/rosbags/your_rosbag

import rosbag2_py
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
import numpy as np
import sys
import os
import math
from matplotlib.patches import Ellipse

def quaternion_to_yaw(quat):
    """Convert quaternion to yaw angle in radians"""
    # Yaw (z-axis rotation)
    siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y)
    cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return yaw

def plot_trajectories_with_covariance(bag_directory):
    # Reader initialisieren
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
    
    # Nachrichtentypen importieren
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    
    # Alle benötigten Topics filtern
    storage_filter = rosbag2_py.StorageFilter()
    storage_filter.topics = ['/uwb_pose_smoothed', '/uwb_pose', '/odometry/filtered']
    reader.set_filter(storage_filter)
    
    # Daten sammeln für alle Trajektorien
    uwb_smooth_x, uwb_smooth_y, uwb_smooth_yaw = [], [], []
    uwb_raw_x, uwb_raw_y, uwb_raw_yaw = [], [], []
    filtered_x, filtered_y, yaw_filtered = [], [], []
    filtered_covariances = []
    
    message_count = 0
    uwb_smooth_count = 0
    uwb_raw_count = 0
    filtered_count = 0
    
    print("Reading bag file...")
    
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        message_count += 1
        
        try:
            if topic == '/uwb_pose_smoothed':
                # Geglättete UWB-Daten
                msg = deserialize_message(data, PoseWithCovarianceStamped)
                x = msg.pose.pose.position.x
                y = msg.pose.pose.position.y
                quat = msg.pose.pose.orientation
                yaw = quaternion_to_yaw(quat)
                
                # Prüfe auf gültige Werte
                if abs(x) < 100 and abs(y) < 100:
                    uwb_smooth_x.append(x)
                    uwb_smooth_y.append(y)
                    uwb_smooth_yaw.append(yaw)
                    uwb_smooth_count += 1
                
            elif topic == '/uwb_pose':
                # Rohe UWB-Daten
                msg = deserialize_message(data, PoseWithCovarianceStamped)
                x = msg.pose.pose.position.x
                y = msg.pose.pose.position.y
                quat = msg.pose.pose.orientation
                yaw = quaternion_to_yaw(quat)
                
                # Prüfe auf gültige Werte
                if abs(x) < 100 and abs(y) < 100:
                    uwb_raw_x.append(x)
                    uwb_raw_y.append(y)
                    uwb_raw_yaw.append(yaw)
                    uwb_raw_count += 1
            
            elif topic == '/odometry/filtered':
                # Filtered odometry
                msg = deserialize_message(data, Odometry)
                x = msg.pose.pose.position.x
                y = msg.pose.pose.position.y
                quat = msg.pose.pose.orientation
                yaw = quaternion_to_yaw(quat)
                covariance = msg.pose.covariance
                
                # Prüfe auf extrem große/unrealistische Werte
                if abs(x) < 1e10 and abs(y) < 1e10:
                    filtered_x.append(x)
                    filtered_y.append(y)
                    yaw_filtered.append(yaw)
                    filtered_covariances.append(covariance)
                    filtered_count += 1
                    
        except Exception as e:
            print(f"Error at message {message_count} ({topic}): {e}")
            continue
    
    print(f"\n=== Processing Statistics ===")
    print(f"Total messages: {message_count}")
    print(f"Raw UWB messages: {uwb_raw_count}")
    print(f"Smoothed UWB messages: {uwb_smooth_count}")
    print(f"Filtered Odometry messages: {filtered_count}")
    
    if not uwb_smooth_x and not uwb_raw_x:
        print("No valid UWB data found")
        return
    
    if not filtered_x:
        print("No valid Filtered Odometry data found")
        return
    
    # Debug info
    if uwb_raw_x:
        print(f"Raw UWB start: ({uwb_raw_x[0]:.3f}, {uwb_raw_y[0]:.3f}), yaw: {math.degrees(uwb_raw_yaw[0]):.1f}°")
    if uwb_smooth_x:
        print(f"Smoothed UWB start: ({uwb_smooth_x[0]:.3f}, {uwb_smooth_y[0]:.3f}), yaw: {math.degrees(uwb_smooth_yaw[0]):.1f}°")
    print(f"Filtered Odom start (original): ({filtered_x[0]:.3f}, {filtered_y[0]:.3f}), yaw: {math.degrees(yaw_filtered[0]):.1f}°")
    
    # Referenz für Alignment: Benutze rohe UWB-Daten wenn verfügbar, sonst geglättete
    if uwb_raw_x:
        reference_x = uwb_raw_x
        reference_y = uwb_raw_y
    else:
        reference_x = uwb_smooth_x
        reference_y = uwb_smooth_y
    
    # Align filtered trajectory to reference
    if reference_x and filtered_x and yaw_filtered:
        # Step 1: Compute yaw offset from trajectory directions BEFORE translation
        start_idx = 20
        n_fit = min(100, len(filtered_x) - start_idx - 1)
        
        if n_fit > 0 and len(reference_x) > start_idx + n_fit:
            # Compute direction vectors from original coordinates
            ref_dx = reference_x[start_idx + n_fit] - reference_x[start_idx]
            ref_dy = reference_y[start_idx + n_fit] - reference_y[start_idx]
            ref_angle = math.atan2(ref_dy, ref_dx)
            
            filtered_dx = filtered_x[start_idx + n_fit] - filtered_x[start_idx]
            filtered_dy = filtered_y[start_idx + n_fit] - filtered_y[start_idx]
            filtered_angle = math.atan2(filtered_dy, filtered_dx)
            
            offset_yaw = ref_angle - filtered_angle
        else:
            offset_yaw = 0
        
        # Normalize yaw to [-pi, pi]
        offset_yaw = (offset_yaw + math.pi) % (2 * math.pi) - math.pi
        
        print(f"Yaw offset computed from trajectory directions ({n_fit} messages starting from {start_idx}): {math.degrees(offset_yaw):.1f}°")
        
        # Step 2: Rotate filtered trajectory around its own starting point
        cx_filtered, cy_filtered = filtered_x[0], filtered_y[0]
        cos_theta = math.cos(offset_yaw)
        sin_theta = math.sin(offset_yaw)
        
        filtered_x_rot = [cx_filtered + (x - cx_filtered) * cos_theta - (y - cy_filtered) * sin_theta for x, y in zip(filtered_x, filtered_y)]
        filtered_y_rot = [cy_filtered + (x - cx_filtered) * sin_theta + (y - cy_filtered) * cos_theta for x, y in zip(filtered_x, filtered_y)]
        
        # Step 3: Translate to align starting positions
        offset_x = reference_x[0] - filtered_x_rot[0]
        offset_y = reference_y[0] - filtered_y_rot[0]
        
        filtered_x_aligned = [x + offset_x for x in filtered_x_rot]
        filtered_y_aligned = [y + offset_y for y in filtered_y_rot]
        
        print(f"Offset applied: Rotation {math.degrees(offset_yaw):.1f}°, Translation ({offset_x:.3f}, {offset_y:.3f})")
        print(f"Reference start: ({reference_x[0]:.3f}, {reference_y[0]:.3f})")
        print(f"Filtered Odom start (aligned): ({filtered_x_aligned[0]:.3f}, {filtered_y_aligned[0]:.3f})")
    else:
        filtered_x_aligned = filtered_x
        filtered_y_aligned = filtered_y
    
    # Plot erstellen
    plt.figure(figsize=(14, 10))
    
    # 1. Rohe UWB Trajectory (wenn verfügbar)
    if uwb_raw_x:
        plt.plot(uwb_raw_x, uwb_raw_y, 'gray', linewidth=1.5, alpha=0.6, label='Raw UWB Pose')
        # Punkte für Start/Ende
        plt.scatter(uwb_raw_x[0], uwb_raw_y[0], color='black', s=80, 
                   marker='o', edgecolors='white', linewidth=1, alpha=0.7, zorder=9)
        plt.scatter(uwb_raw_x[-1], uwb_raw_y[-1], color='gray', s=80, 
                   marker='s', edgecolors='white', linewidth=1, alpha=0.7, zorder=9)
    
    # 2. Geglättete UWB Trajectory (Ground Truth)
    if uwb_smooth_x:
        plt.plot(uwb_smooth_x, uwb_smooth_y, 'b-', linewidth=2.5, alpha=0.8, label='Smoothed UWB Pose')
        
        # Start and end markers für geglättete UWB
        if len(uwb_smooth_x) > 0:
            plt.scatter(uwb_smooth_x[0], uwb_smooth_y[0], color='darkblue', s=150, 
                       marker='o', edgecolors='black', linewidth=2, 
                       label='UWB Smooth Start', zorder=10)
        if len(uwb_smooth_x) > 1:
            plt.scatter(uwb_smooth_x[-1], uwb_smooth_y[-1], color='blue', s=150, 
                       marker='s', edgecolors='black', linewidth=2, 
                       label='UWB Smooth End', zorder=10)
    
    # 3. Aligned Filtered Trajectory
    plt.plot(filtered_x_aligned, filtered_y_aligned, 'r-', linewidth=2.0, alpha=0.9, label='Position Estimation')
    
    # Start and end markers for Filtered
    if len(filtered_x_aligned) > 0:
        plt.scatter(filtered_x_aligned[0], filtered_y_aligned[0], color='darkred', s=150, 
                   marker='o', edgecolors='black', linewidth=2, 
                   label='Position Estimation Start', zorder=10)
    if len(filtered_x_aligned) > 1:
        plt.scatter(filtered_x_aligned[-1], filtered_y_aligned[-1], color='red', s=150, 
                   marker='s', edgecolors='black', linewidth=2, 
                   label='Position Estimation End', zorder=10)

    # Plot settings
    plt.xlabel('X Position [m]', fontsize=14)
    plt.ylabel('Y Position [m]', fontsize=14)
    title = 'Trajectory Comparison: Raw vs Smoothed UWB vs Position Estimation'
    if uwb_raw_x and uwb_smooth_x:
        title += ' (All Trajectories)'
    plt.title(title, fontsize=16, fontweight='bold')
    plt.axis('equal')
    plt.grid(True, alpha=0.4, linestyle='--')
    
    # Legend
    handles, labels = plt.gca().get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    plt.legend(by_label.values(), by_label.keys(), 
               fontsize=11, loc='best', framealpha=0.9, shadow=True)
    
    # Statistics text box
    stats_text = ""
    if uwb_raw_x:
        stats_text += f'Raw UWB: {len(uwb_raw_x)} points\n'
        stats_text += f'Δx={max(uwb_raw_x)-min(uwb_raw_x):.2f}m, Δy={max(uwb_raw_y)-min(uwb_raw_y):.2f}m\n\n'
    if uwb_smooth_x:
        stats_text += f'Smoothed UWB: {len(uwb_smooth_x)} points\n'
        stats_text += f'Δx={max(uwb_smooth_x)-min(uwb_smooth_x):.2f}m, Δy={max(uwb_smooth_y)-min(uwb_smooth_y):.2f}m\n\n'
    if filtered_x_aligned:
        stats_text += f'Filtered Odom: {len(filtered_x_aligned)} points\n'
        stats_text += f'Δx={max(filtered_x_aligned)-min(filtered_x_aligned):.2f}m, Δy={max(filtered_y_aligned)-min(filtered_y_aligned):.2f}m'
    
    if stats_text:
        plt.text(0.02, 0.98, stats_text, transform=plt.gca().transAxes,
                 verticalalignment='top', fontsize=10,
                 bbox=dict(boxstyle='round', facecolor='lightgray', alpha=0.9))
    
    # Add offset info
    if 'offset_x' in locals():
        offset_text = f'Alignment applied to Filtered Odom:\nTranslation: Δx={offset_x:.3f}m, Δy={offset_y:.3f}m\nRotation: {math.degrees(offset_yaw):.1f}°'
        plt.text(0.02, 0.02, offset_text, transform=plt.gca().transAxes,
                 verticalalignment='bottom', fontsize=9,
                 bbox=dict(boxstyle='round', facecolor='lightyellow', alpha=0.8))
    
    plt.tight_layout()
    
    # Create target directory
    target_dir = os.path.join(os.getcwd(), 'figures', 'pos_plot')
    os.makedirs(target_dir, exist_ok=True)
    
    # Save file
    bag_name = os.path.basename(os.path.normpath(bag_directory))
    output_file = os.path.join(target_dir, f'trajectory_comparison_all_{bag_name}.png')
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"\nPlot saved as: {output_file}")
    
    # Erstelle zusätzlichen Plot nur für UWB-Vergleich
    if uwb_raw_x and uwb_smooth_x:
        plt.figure(figsize=(12, 8))
        plt.plot(uwb_raw_x, uwb_raw_y, 'gray', linewidth=1.5, alpha=0.6, label='Raw UWB')
        plt.plot(uwb_smooth_x, uwb_smooth_y, 'b-', linewidth=2.0, alpha=0.8, label='Smoothed UWB')
        
        # Start/End Marker
        plt.scatter(uwb_raw_x[0], uwb_raw_y[0], color='black', s=100, marker='o', 
                   edgecolors='white', linewidth=1, label='Raw Start')
        plt.scatter(uwb_raw_x[-1], uwb_raw_y[-1], color='gray', s=100, marker='s', 
                   edgecolors='white', linewidth=1, label='Raw End')
        plt.scatter(uwb_smooth_x[0], uwb_smooth_y[0], color='darkblue', s=100, marker='o', 
                   edgecolors='black', linewidth=1.5, label='Smooth Start')
        plt.scatter(uwb_smooth_x[-1], uwb_smooth_y[-1], color='blue', s=100, marker='s', 
                   edgecolors='black', linewidth=1.5, label='Smooth End')
        
        plt.xlabel('X Position [m]', fontsize=12)
        plt.ylabel('Y Position [m]', fontsize=12)
        plt.title('UWB Pose: Raw vs Smoothed Comparison', fontsize=14, fontweight='bold')
        plt.axis('equal')
        plt.grid(True, alpha=0.3, linestyle='--')
        plt.legend(fontsize=10)
        plt.tight_layout()
        
        uwb_only_file = os.path.join(target_dir, f'uwb_comparison_{bag_name}.png')
        plt.savefig(uwb_only_file, dpi=300, bbox_inches='tight')
        print(f"UWB comparison plot saved as: {uwb_only_file}")
    
    # Print statistics
    print("\n=== Detailed Statistics ===")
    if uwb_raw_x:
        print(f"\nRaw UWB Trajectory:")
        print(f"  Points: {len(uwb_raw_x)}")
        print(f"  X Range: {min(uwb_raw_x):.3f} to {max(uwb_raw_x):.3f} m (Δ={max(uwb_raw_x)-min(uwb_raw_x):.3f}m)")
        print(f"  Y Range: {min(uwb_raw_y):.3f} to {max(uwb_raw_y):.3f} m (Δ={max(uwb_raw_y)-min(uwb_raw_y):.3f}m)")
    
    if uwb_smooth_x:
        print(f"\nSmoothed UWB Trajectory:")
        print(f"  Points: {len(uwb_smooth_x)}")
        print(f"  X Range: {min(uwb_smooth_x):.3f} to {max(uwb_smooth_x):.3f} m (Δ={max(uwb_smooth_x)-min(uwb_smooth_x):.3f}m)")
        print(f"  Y Range: {min(uwb_smooth_y):.3f} to {max(uwb_smooth_y):.3f} m (Δ={max(uwb_smooth_y)-min(uwb_smooth_y):.3f}m)")
        if uwb_raw_x and len(uwb_raw_x) == len(uwb_smooth_x):
            # Berechne Differenzen
            diff_x = np.array(uwb_smooth_x) - np.array(uwb_raw_x)
            diff_y = np.array(uwb_smooth_y) - np.array(uwb_raw_y)
            print(f"  Smoothing effect:")
            print(f"    Δx mean: {np.mean(diff_x):.4f} m, std: {np.std(diff_x):.4f} m")
            print(f"    Δy mean: {np.mean(diff_y):.4f} m, std: {np.std(diff_y):.4f} m")

if __name__ == '__main__':
    if len(sys.argv) != 2:
        print("Usage: python plot_trajectories.py <bag_directory>")
        print("Example: python plot_trajectories.py /root/ros2_ws/rosbags/rosbag_eight_smoothed")
        sys.exit(1)
    
    plot_trajectories_with_covariance(sys.argv[1])