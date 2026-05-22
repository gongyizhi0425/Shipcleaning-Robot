#!/usr/bin/env python3
import rosbag2_py
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
import numpy as np
import sys
import os
import math
from matplotlib.patches import Ellipse
# import tf_transformations  # Entfernt, da nicht verfügbar

def quaternion_to_yaw(quat):
    """Convert quaternion to yaw angle in radians using math"""
    x, y, z, w = quat.x, quat.y, quat.z, quat.w
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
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
    
    # Topics filtern
    storage_filter = rosbag2_py.StorageFilter()
    storage_filter.topics = ['/uwb_pose_viz', '/odometry/filtered']
    reader.set_filter(storage_filter)
    
    # Daten sammeln
    uwb_x, uwb_y = [], []
    odom_x, odom_y = [], []
    odom_covariances = []
    
    message_count = 0
    uwb_count = 0
    odom_count = 0
    
    print("Reading bag file...")
    
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        message_count += 1
        
        try:
            if topic == '/uwb_pose_viz':
                # UWB ist PoseWithCovarianceStamped
                msg = deserialize_message(data, PoseWithCovarianceStamped)
                x = msg.pose.pose.position.x
                y = msg.pose.pose.position.y
                
                # Prüfe auf gültige Werte
                if abs(x) < 100 and abs(y) < 100:  # Realistische Werte
                    uwb_x.append(x)
                    uwb_y.append(y)
                    uwb_count += 1
                
            elif topic == '/odometry/filtered':
                # Odom ist Odometry
                msg = deserialize_message(data, Odometry)
                x = msg.pose.pose.position.x
                y = msg.pose.pose.position.y
                covariance = msg.pose.covariance
                
                # Prüfe auf extrem große/unrealistische Werte
                if abs(x) < 1e10 and abs(y) < 1e10:
                    odom_x.append(x)
                    odom_y.append(y)
                    odom_covariances.append(covariance)
                    odom_count += 1
                    
        except Exception as e:
            print(f"Error at message {message_count} ({topic}): {e}")
            continue
    
    print(f"\n=== Processing Statistics ===")
    print(f"Total messages: {message_count}")
    print(f"Valid UWB messages: {uwb_count}")
    print(f"Valid Odom messages: {odom_count}")
    
    if not uwb_x:
        print("No valid UWB data found")
        return
    
    if not odom_x:
        print("No valid Odom data found")
        return
    
    # Debug info
    print(f"\nUWB start: ({uwb_x[0]:.3f}, {uwb_y[0]:.3f})")
    print(f"Odom start (original): ({odom_x[0]:.3f}, {odom_y[0]:.3f})")
    
    # Verschiebe Odom-Trajektorie zum UWB-Startpunkt
    if uwb_x and odom_x:
        # Berechne Verschiebung: UWB_Start - Odom_Start
        offset_x = uwb_x[0] - odom_x[0]
        offset_y = uwb_y[0] - odom_y[0]
        
        print(f"Offset applied: Translation ({offset_x:.3f}, {offset_y:.3f})")
        
        # Wende Verschiebung auf alle Odom-Punkte an
        odom_x_aligned = [x + offset_x for x in odom_x]
        odom_y_aligned = [y + offset_y for y in odom_y]
        
        print(f"Odom start (aligned): ({odom_x_aligned[0]:.3f}, {odom_y_aligned[0]:.3f})")
    else:
        odom_x_aligned = odom_x
        odom_y_aligned = odom_y
    
    # Plot erstellen
    plt.figure(figsize=(14, 10))
    
    # 1. UWB Trajectory
    plt.plot(uwb_x, uwb_y, 'b-', linewidth=2.5, alpha=0.8, label='Ground Truth')
    
    # Start and end markers for UWB
    if len(uwb_x) > 0:
        plt.scatter(uwb_x[0], uwb_y[0], color='darkblue', s=150, 
                   marker='o', edgecolors='black', linewidth=2, 
                   label='Ground Truth Start', zorder=10)
    if len(uwb_x) > 1:
        plt.scatter(uwb_x[-1], uwb_y[-1], color='blue', s=150, 
                   marker='s', edgecolors='black', linewidth=2, 
                   label='Ground Truth End', zorder=10)
    
    # 2. Aligned Odom Trajectory
    plt.plot(odom_x_aligned, odom_y_aligned, 'r-', linewidth=2.0, alpha=0.9, label='Position Estimation')
    
    # Start and end markers for Odom
    if len(odom_x_aligned) > 0:
        plt.scatter(odom_x_aligned[0], odom_y_aligned[0], color='darkred', s=150, 
                   marker='o', edgecolors='black', linewidth=2, 
                   label='Position Estimation Start', zorder=10)
    if len(odom_x_aligned) > 1:
        plt.scatter(odom_x_aligned[-1], odom_y_aligned[-1], color='red', s=150, 
                   marker='s', edgecolors='black', linewidth=2, 
                   label='Position Estimation End', zorder=10)
    
    # 3. Covariance ellipses for Odom (only if we have covariance data)
    # if odom_covariances and len(odom_covariances) == len(odom_x_aligned):
    #     print(f"\nPlotting covariance ellipses...")
    #     ellipsen_step = max(1, len(odom_x_aligned) // 30)
    #     ellipse_count = 0
    #     valid_ellipse_count = 0
    #     for i in range(0, len(odom_x_aligned), ellipsen_step):
    #         if i < len(odom_covariances):
    #             cov = odom_covariances[i]
    #             if len(cov) < 36:
    #                 continue
    #             cov_xx = cov[0]  
    #             cov_yy = cov[7] 
    #             cov_xy = cov[1] 
    #             if (np.isnan(cov_xx) or np.isnan(cov_yy) or np.isnan(cov_xy) or
    #                 cov_xx <= 0 or cov_yy <= 0):
    #                 continue
    #             trace = cov_xx + cov_yy
    #             determinant = cov_xx * cov_yy - cov_xy * cov_xy
    #             discriminant = trace * trace - 4 * determinant
    #             if discriminant < 0:
    #                 continue
    #             lambda1 = (trace + math.sqrt(discriminant)) / 2
    #             lambda2 = (trace - math.sqrt(discriminant)) / 2
    #             if lambda1 <= 0 or lambda2 <= 0:
    #                 continue
    #             if abs(cov_xy) < 1e-10:
    #                 angle = 0
    #             else:
    #                 angle = 0.5 * math.atan2(2 * cov_xy, cov_xx - cov_yy)
    #                 angle = math.degrees(angle)
    #             scale_factor = 2.0  # 2-sigma
    #             width = scale_factor * 2 * math.sqrt(lambda1)
    #             height = scale_factor * 2 * math.sqrt(lambda2)
    #             if width <= 0 or height <= 0 or width > 10 or height > 10:
    #                 continue
    #             ellipse = Ellipse(
    #                 xy=(odom_x_aligned[i], odom_y_aligned[i]), 
    #                 width=width, 
    #                 height=height,
    #                 angle=angle, 
    #                 alpha=0.2,
    #                 color='red',
    #                 edgecolor='red',
    #                 linewidth=0.8,
    #                 linestyle='-',
    #                 zorder=1,
    #                 label='Odom 2σ Covariance' if ellipse_count == 0 else ""
    #             )
    #             plt.gca().add_patch(ellipse)
    #             ellipse_count += 1
    #             valid_ellipse_count += 1
    #     print(f"Successfully plotted {valid_ellipse_count} covariance ellipses")
    
    # Plot settings
    plt.xlabel('X Position [m]', fontsize=14)
    plt.ylabel('Y Position [m]', fontsize=14)
    plt.title('Ground Truth vs Position Estimation (Aligned: Translation)', fontsize=16, fontweight='bold')
    plt.axis('equal')
    plt.grid(True, alpha=0.4, linestyle='--')
    
    # Legend with unique entries
    handles, labels = plt.gca().get_legend_handles_labels()
    unique_labels = dict(zip(labels, handles))
    plt.legend(unique_labels.values(), unique_labels.keys(), 
               fontsize=11, loc='best', framealpha=0.9, shadow=True)
    
    # Statistics text box
    stats_text = ""
    if uwb_x:
        stats_text += f'UWB: {len(uwb_x)} points\n'
        stats_text += f'Δx={max(uwb_x)-min(uwb_x):.2f}m, Δy={max(uwb_y)-min(uwb_y):.2f}m\n'
    if odom_x_aligned:
        stats_text += f'Odom: {len(odom_x_aligned)} points\n'
        stats_text += f'Δx={max(odom_x_aligned)-min(odom_x_aligned):.2f}m, Δy={max(odom_y_aligned)-min(odom_y_aligned):.2f}m\n'
        if odom_covariances:
            valid_covs = [cov for cov in odom_covariances 
                         if len(cov) >= 36 and not np.isnan(cov[0]) and not np.isnan(cov[7])]
            if valid_covs:
                avg_cov_xx = np.mean([cov[0] for cov in valid_covs])
                avg_cov_yy = np.mean([cov[7] for cov in valid_covs])
                stats_text += f'Avg σ²: x={avg_cov_xx:.4f}, y={avg_cov_yy:.4f} m²'
    
    if stats_text:
        plt.text(0.02, 0.98, stats_text, transform=plt.gca().transAxes,
                 verticalalignment='top', fontsize=10,
                 bbox=dict(boxstyle='round', facecolor='lightgray', alpha=0.9))
    
    # Add offset info
    if 'offset_x' in locals():
        offset_text = f'Alignment applied to Odom:\nTranslation: Δx={offset_x:.3f}m, Δy={offset_y:.3f}m'
        plt.text(0.02, 0.02, offset_text, transform=plt.gca().transAxes,
                 verticalalignment='bottom', fontsize=9,
                 bbox=dict(boxstyle='round', facecolor='lightyellow', alpha=0.8))
    
    plt.tight_layout()
    
    # Create target directory
    target_dir = '/root/ros2_ws/figures/pos_covariance_plot'
    os.makedirs(target_dir, exist_ok=True)
    
    # Save file
    bag_name = os.path.basename(os.path.normpath(bag_directory))
    output_file = os.path.join(target_dir, f'trajectory_comparison_aligned_{bag_name}.png')
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"\nPlot saved as: {output_file}")
    
    # Detailed console output
    print("\n=== Detailed Statistics ===")
    if uwb_x:
        print(f"\nUWB Trajectory:")
        print(f"  Points: {len(uwb_x)}")
        print(f"  X: Min={min(uwb_x):.3f}, Max={max(uwb_x):.3f}, Mean={np.mean(uwb_x):.3f} m")
        print(f"  Y: Min={min(uwb_y):.3f}, Max={max(uwb_y):.3f}, Mean={np.mean(uwb_y):.3f} m")
        print(f"  Start: ({uwb_x[0]:.3f}, {uwb_y[0]:.3f})")
        print(f"  End: ({uwb_x[-1]:.3f}, {uwb_y[-1]:.3f})")
        print(f"  Range: Δx={max(uwb_x)-min(uwb_x):.3f}m, Δy={max(uwb_y)-min(uwb_y):.3f}m")
    
    if odom_x:
        print(f"\nOdom Trajectory (Original):")
        print(f"  Points: {len(odom_x)}")
        print(f"  X: Min={min(odom_x):.3f}, Max={max(odom_x):.3f}, Mean={np.mean(odom_x):.3f} m")
        print(f"  Y: Min={min(odom_y):.3f}, Max={max(odom_y):.3f}, Mean={np.mean(odom_y):.3f} m")
        
        print(f"\nOdom Trajectory (Aligned to UWB start):")
        print(f"  X: Min={min(odom_x_aligned):.3f}, Max={max(odom_x_aligned):.3f}, Mean={np.mean(odom_x_aligned):.3f} m")
        print(f"  Y: Min={min(odom_y_aligned):.3f}, Max={max(odom_y_aligned):.3f}, Mean={np.mean(odom_y_aligned):.3f} m")
        print(f"  Start: ({odom_x_aligned[0]:.3f}, {odom_y_aligned[0]:.3f})")
        print(f"  End: ({odom_x_aligned[-1]:.3f}, {odom_y_aligned[-1]:.3f})")
        print(f"  Range: Δx={max(odom_x_aligned)-min(odom_x_aligned):.3f}m, Δy={max(odom_y_aligned)-min(odom_y_aligned):.3f}m")
    
    if odom_covariances:
        valid_covs = [cov for cov in odom_covariances 
                     if len(cov) >= 36 and not np.isnan(cov[0]) and not np.isnan(cov[7])]
        if valid_covs:
            print(f"\nCovariance Statistics:")
            print(f"  Valid covariance matrices: {len(valid_covs)}")
            avg_cov_xx = np.mean([cov[0] for cov in valid_covs])
            avg_cov_yy = np.mean([cov[7] for cov in valid_covs])
            std_x = np.sqrt(avg_cov_xx)
            std_y = np.sqrt(avg_cov_yy)
            print(f"  Average σ_x²: {avg_cov_xx:.6f} m² (σ_x = {std_x:.3f} m)")
            print(f"  Average σ_y²: {avg_cov_yy:.6f} m² (σ_y = {std_y:.3f} m)")
    
    # plt.show()  # Commented out to avoid GUI issues in headless environments

if __name__ == '__main__':
    if len(sys.argv) != 2:
        print("Usage: python plot_trajectories.py <bag_directory>")
        print("Example: python plot_trajectories.py /root/ros2_ws/rosbags/rosbag_20251201_084857")
        sys.exit(1)
    
    plot_trajectories_with_covariance(sys.argv[1])