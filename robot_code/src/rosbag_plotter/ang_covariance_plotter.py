#!/usr/bin/env python3
import rosbag2_py
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
import numpy as np
import sys
import os
from scipy.spatial.transform import Rotation as R
from scipy import interpolate

def normalize_angle(angle_deg):
    """Normalize angle to range [-180, 180) degrees"""
    angle_norm = ((angle_deg + 180) % 360) - 180
    return angle_norm

def quaternion_to_yaw(quat):
    """Converts Quaternion to Yaw angle in degrees"""
    r = R.from_quat([quat.x, quat.y, quat.z, quat.w])
    yaw_rad = r.as_euler('xyz')[2]  # Yaw in radians
    return np.degrees(yaw_rad)

def smooth_angle_transition(angles_deg, reference_angles=None):
    """Smooth angle transitions to avoid 180° jumps"""
    if len(angles_deg) == 0:
        return angles_deg
    
    angles_smooth = [angles_deg[0]]
    
    for i in range(1, len(angles_deg)):
        current = angles_deg[i]
        prev = angles_smooth[-1]
        
        # Check for discontinuity (jump near ±180°)
        diff = current - prev
        
        # If jump is larger than 180°, adjust by 360° to keep continuity
        if diff > 180:
            current -= 360
        elif diff < -180:
            current += 360
        
        angles_smooth.append(current)
    
    return angles_smooth

def align_angles_to_reference(angles_deg, reference_angles):
    """Align angles to reference while maintaining continuity"""
    if len(angles_deg) == 0 or len(reference_angles) == 0:
        return angles_deg
    
    # Smooth both sequences first
    angles_smooth = smooth_angle_transition(angles_deg)
    reference_smooth = smooth_angle_transition(reference_angles)
    
    # Calculate average offset at the beginning
    if len(reference_smooth) > 10 and len(angles_smooth) > 10:
        # Use average of first 10 samples for better alignment
        ref_start = np.mean(reference_smooth[:10])
        ang_start = np.mean(angles_smooth[:10])
    else:
        ref_start = reference_smooth[0]
        ang_start = angles_smooth[0]
    
    # Calculate offset
    offset = ref_start - ang_start
    
    # Apply offset
    angles_aligned = [angle + offset for angle in angles_smooth]
    
    return angles_aligned

def plot_aligned_yaw_comparison(bag_directory):
    # Open reader
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_directory, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('cdr', 'cdr')
    )
    
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    
    # Collect data
    uwb_t, uwb_yaw = [], []
    ekf_t, ekf_yaw, ekf_yaw_std = [], [], []
    
    start_time = None
    
    # Nur /odometry/filtered und /uwb_pose_viz lesen - /odom wird ignoriert
    storage_filter = rosbag2_py.StorageFilter()
    storage_filter.topics = ['/uwb_pose_viz', '/odometry/filtered']
    reader.set_filter(storage_filter)
    
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        
        try:
            # UWB messages
            if topic == '/uwb_pose_viz':
                msg = deserialize_message(data, PoseWithCovarianceStamped)
                
                # Calculate time
                if start_time is None:
                    start_time = timestamp
                t = (timestamp - start_time) / 1e9
                
                # Calculate yaw
                yaw = quaternion_to_yaw(msg.pose.pose.orientation)
                
                uwb_t.append(t)
                uwb_yaw.append(yaw)
                
            # Nur /odometry/filtered messages (EKF)
            elif topic == '/odometry/filtered':
                try:
                    msg = deserialize_message(data, Odometry)
                    covariance = msg.pose.covariance
                    orientation = msg.pose.pose.orientation
                except:
                    # Fallback für den Fall, dass es ein PoseWithCovarianceStamped ist
                    msg = deserialize_message(data, PoseWithCovarianceStamped)
                    covariance = msg.pose.covariance
                    orientation = msg.pose.pose.orientation
                
                # Calculate time
                if start_time is None:
                    start_time = timestamp
                t = (timestamp - start_time) / 1e9
                
                # Calculate yaw
                yaw = quaternion_to_yaw(orientation)
                
                # Extract yaw std
                yaw_std = 0
                if len(covariance) >= 36:
                    yaw_var = covariance[35]
                    if yaw_var >= 0:
                        yaw_std = np.sqrt(yaw_var)
                
                ekf_t.append(t)
                ekf_yaw.append(yaw)
                ekf_yaw_std.append(yaw_std)
                    
        except Exception:
            continue
    
    if not uwb_t or not ekf_t:
        print("Warnung: Keine UWB oder EKF Daten gefunden!")
        return
    
    # Process angles for smooth display
    uwb_yaw_processed = smooth_angle_transition(uwb_yaw)
    ekf_yaw_aligned = align_angles_to_reference(ekf_yaw, uwb_yaw_processed)
    
    # Convert std to degrees
    ekf_yaw_std_deg = np.degrees(np.array(ekf_yaw_std))
    
    # Create interpolation function for UWB
    if len(uwb_t) > 1 and len(ekf_t) > 1:
        f_uwb = interpolate.interp1d(uwb_t, uwb_yaw_processed, 
                                    kind='linear', bounds_error=False, 
                                    fill_value='extrapolate')
        uwb_interp = f_uwb(ekf_t)
        
        # Calculate error statistics
        yaw_error = np.array(ekf_yaw_aligned) - uwb_interp
        yaw_error_normalized = np.array([normalize_angle(e) for e in yaw_error])
        
        # Calculate coverage statistics
        within_1sigma = np.abs(yaw_error_normalized) <= ekf_yaw_std_deg
        within_2sigma = np.abs(yaw_error_normalized) <= 2*ekf_yaw_std_deg
        
        percentage_1sigma = np.sum(within_1sigma) / len(yaw_error_normalized) * 100
        percentage_2sigma = np.sum(within_2sigma) / len(yaw_error_normalized) * 100
        
        # Calculate error metrics
        mean_error = np.mean(yaw_error_normalized)
        std_error = np.std(yaw_error_normalized)
        max_error = np.max(np.abs(yaw_error_normalized))
        rms_error = np.sqrt(np.mean(yaw_error_normalized**2))
    else:
        # Default values if interpolation not possible
        percentage_1sigma = 0
        percentage_2sigma = 0
        mean_error = 0
        std_error = 0
        max_error = 0
        rms_error = 0
    
    # Create plot
    plt.figure(figsize=(14, 8))
    
    # Plot UWB yaw
    plt.plot(uwb_t, uwb_yaw_processed, 'b-', linewidth=2.5, 
            label='UWB Yaw', alpha=0.9, zorder=10)
    
    # Plot aligned EKF yaw with uncertainty
    plt.plot(ekf_t, ekf_yaw_aligned, 'r-', linewidth=2.0, 
            label='EKF Yaw (Aligned)', alpha=0.9, zorder=9)
    
    # Fill ±1σ uncertainty area
    plt.fill_between(ekf_t, 
                    ekf_yaw_aligned - ekf_yaw_std_deg, 
                    ekf_yaw_aligned + ekf_yaw_std_deg, 
                    color='green', alpha=0.2, label='±1σ Uncertainty', zorder=5)
    
    # Add ±2σ lines
    plt.plot(ekf_t, ekf_yaw_aligned + 2*ekf_yaw_std_deg, 
            'g--', linewidth=0.8, alpha=0.3, label='±2σ Boundary', zorder=8)
    plt.plot(ekf_t, ekf_yaw_aligned - 2*ekf_yaw_std_deg, 
            'g--', linewidth=0.8, alpha=0.3, zorder=8)
    
    # Plot settings
    plt.xlabel('Time [s]', fontsize=12)
    plt.ylabel('Yaw Angle [°]', fontsize=12)
    plt.title('Yaw Comparison: UWB vs EKF Filtered Odometry', fontsize=14, fontweight='bold')
    plt.grid(True, alpha=0.3, linestyle='--')
    
    # Add statistics text box
    stats_text = (f'Error Statistics (EKF vs UWB):\n'
                 f'Mean: {mean_error:.2f}°\n'
                 f'Std: {std_error:.2f}°\n'
                 f'Max: {max_error:.2f}°\n'
                 f'RMS: {rms_error:.2f}°\n\n'
                 f'Within ±1σ: {percentage_1sigma:.1f}%\n'
                 f'Within ±2σ: {percentage_2sigma:.1f}%')
    
    plt.text(0.02, 0.98, stats_text, transform=plt.gca().transAxes,
             verticalalignment='top', fontsize=10,
             bbox=dict(boxstyle='round', facecolor='lightgray', alpha=0.9))
    
    # Add legend
    plt.legend(fontsize=10, loc='best')
    
    # Adjust layout
    plt.tight_layout()
    
    # Save to target directory
    target_dir = '/root/ros2_ws/figures/ang_covariance_plot'
    os.makedirs(target_dir, exist_ok=True)
    
    bag_name = os.path.basename(os.path.normpath(bag_directory))
    output_file = os.path.join(target_dir, f'yaw_aligned_ekf_only_{bag_name}.png')
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    
    print(f"Plot gespeichert: {output_file}")
    print(f"Datenpunkte: UWB={len(uwb_t)}, EKF={len(ekf_t)}")
    
    plt.show()

if __name__ == '__main__':
    if len(sys.argv) != 2:
        print("Verwendung: python3 script.py <bag_directory>")
        sys.exit(1)
    plot_aligned_yaw_comparison(sys.argv[1])