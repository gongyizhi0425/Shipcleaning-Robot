#!/usr/bin/env python3
"""
Wall-climbing Robot Angular Covariance Plotter (Hull Mode)

专门用于分析墙面爬行机器人的角度数据。
当机器人在垂直墙面上运动时（Roll ≈ -90度），世界坐标系的 Pitch 对应机器人在墙面上的"偏航"（转向）。

使用方法：
    python3 ang_covariance_plotter_hull.py <bag_directory>
"""

import rosbag2_py
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
import numpy as np
import sys
import os
from scipy.spatial.transform import Rotation as R
from scipy import interpolate

# ============== 配置参数 ==============
# 机器人在墙面上的 Roll 角度（弧度），默认 -1.57 rad ≈ -90度
WALL_ROLL_RAD = -1.57

# 是否应用姿态修正（将墙面坐标系旋转回水平面）
APPLY_ORIENTATION_CORRECTION = True
# =====================================


def normalize_angle(angle_deg):
    """Normalize angle to range [-180, 180) degrees"""
    angle_norm = ((angle_deg + 180) % 360) - 180
    return angle_norm


def extract_wall_heading(quat, correction_rotation=None):
    """
    从四元数中提取墙面机器人的"航向角"。
    
    当 Roll ≈ -90度时：
    - 世界坐标系的 Yaw 轴与机器人的 Roll 轴对齐（会发生万向节死锁）
    - 世界坐标系的 Pitch 轴对应机器人在墙面上的转向
    
    Args:
        quat: 四元数消息 (有 x, y, z, w 属性)
        correction_rotation: 可选的修正旋转（scipy Rotation 对象）
    
    Returns:
        heading_deg: 墙面航向角（度）
    """
    r = R.from_quat([quat.x, quat.y, quat.z, quat.w])
    
    if correction_rotation is not None:
        # 应用修正：将墙面坐标系旋转回水平面
        # 这样 Yaw 就能正常表示航向
        r_corrected = correction_rotation * r
        # 修正后可以直接用 Yaw
        heading_rad = r_corrected.as_euler('xyz')[2]
    else:
        # 不修正：直接用 Pitch 作为航向
        # 在 Roll = -90度 时，Pitch 对应墙面上的转向
        heading_rad = r.as_euler('xyz')[1]  # Pitch
    
    return np.degrees(heading_rad)


def smooth_angle_transition(angles_deg):
    """Smooth angle transitions to avoid 180° jumps"""
    if len(angles_deg) == 0:
        return angles_deg
    
    angles_smooth = [angles_deg[0]]
    
    for i in range(1, len(angles_deg)):
        current = angles_deg[i]
        prev = angles_smooth[-1]
        
        diff = current - prev
        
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
    
    angles_smooth = smooth_angle_transition(angles_deg)
    reference_smooth = smooth_angle_transition(reference_angles)
    
    if len(reference_smooth) > 10 and len(angles_smooth) > 10:
        ref_start = np.mean(reference_smooth[:10])
        ang_start = np.mean(angles_smooth[:10])
    else:
        ref_start = reference_smooth[0]
        ang_start = angles_smooth[0]
    
    offset = ref_start - ang_start
    angles_aligned = [angle + offset for angle in angles_smooth]
    
    return angles_aligned


def plot_wall_heading_comparison(bag_directory):
    """
    绘制墙面爬行机器人的航向角对比图。
    
    - UWB 提供参考航向
    - EKF 提供估计航向及其协方差
    """
    # Open reader
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_directory, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('cdr', 'cdr')
    )
    
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    
    # 创建修正旋转（将 -90度 Roll 修正回 0）
    if APPLY_ORIENTATION_CORRECTION:
        # Roll = -90度 => 需要 +90度 修正
        correction_angle = -WALL_ROLL_RAD  # 取反来抵消
        q_correction = R.from_euler('x', correction_angle, degrees=False)
        print(f">>> 墙面模式：应用 Roll 修正 {np.degrees(correction_angle):.1f}° <<<")
        print(f">>> 协方差将从 Pitch 方差 (index 28) 读取 <<<")
    else:
        q_correction = None
        print(">>> 墙面模式：直接使用 Pitch 作为航向（不修正姿态）<<<")
    
    # Collect data
    uwb_t, uwb_heading = [], []
    ekf_t, ekf_heading, ekf_heading_std = [], [], []
    
    start_time = None
    
    # 过滤话题
    storage_filter = rosbag2_py.StorageFilter()
    storage_filter.topics = ['/uwb_pose_viz', '/odometry/filtered']
    reader.set_filter(storage_filter)
    
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        
        try:
            # UWB messages
            if topic == '/uwb_pose_viz':
                msg = deserialize_message(data, PoseWithCovarianceStamped)
                
                if start_time is None:
                    start_time = timestamp
                t = (timestamp - start_time) / 1e9
                
                # 提取墙面航向
                heading = extract_wall_heading(msg.pose.pose.orientation, q_correction)
                
                uwb_t.append(t)
                uwb_heading.append(heading)
                
            # EKF messages
            elif topic == '/odometry/filtered':
                try:
                    msg = deserialize_message(data, Odometry)
                    covariance = msg.pose.covariance
                    orientation = msg.pose.pose.orientation
                except:
                    msg = deserialize_message(data, PoseWithCovarianceStamped)
                    covariance = msg.pose.covariance
                    orientation = msg.pose.pose.orientation
                
                if start_time is None:
                    start_time = timestamp
                t = (timestamp - start_time) / 1e9
                
                # 提取墙面航向
                heading = extract_wall_heading(orientation, q_correction)
                
                # 提取航向标准差
                # 协方差矩阵 6x6，对角线索引：
                # x(0), y(7), z(14), roll(21), pitch(28), yaw(35)
                # 
                # 在墙面模式下：
                # - 世界 Pitch 轴 对应 机器人墙面航向
                # - 所以读取 Pitch 方差 (index 28)
                heading_std = 0
                if len(covariance) >= 36:
                    # 墙面模式：使用 Pitch 方差
                    pitch_var = covariance[28]  # Pitch variance (index 4,4 in 6x6)
                    if pitch_var >= 0:
                        heading_std = np.sqrt(pitch_var)
                
                ekf_t.append(t)
                ekf_heading.append(heading)
                ekf_heading_std.append(heading_std)
                    
        except Exception as e:
            continue
    
    if not uwb_t or not ekf_t:
        print("警告：未找到 UWB 或 EKF 数据！")
        return
    
    print(f"数据读取完成：UWB={len(uwb_t)} 点, EKF={len(ekf_t)} 点")
    
    # 处理角度以平滑显示
    uwb_heading_processed = smooth_angle_transition(uwb_heading)
    ekf_heading_aligned = align_angles_to_reference(ekf_heading, uwb_heading_processed)
    
    # 标准差转换为度
    ekf_heading_std_deg = np.degrees(np.array(ekf_heading_std))
    
    # 统计分析
    if len(uwb_t) > 1 and len(ekf_t) > 1:
        f_uwb = interpolate.interp1d(uwb_t, uwb_heading_processed, 
                                     kind='linear', bounds_error=False, 
                                     fill_value='extrapolate')
        uwb_interp = f_uwb(ekf_t)
        
        # 计算误差
        heading_error = np.array(ekf_heading_aligned) - uwb_interp
        heading_error_normalized = np.array([normalize_angle(e) for e in heading_error])
        
        # 计算覆盖统计
        within_1sigma = np.abs(heading_error_normalized) <= ekf_heading_std_deg
        within_2sigma = np.abs(heading_error_normalized) <= 2 * ekf_heading_std_deg
        
        percentage_1sigma = np.sum(within_1sigma) / len(heading_error_normalized) * 100
        percentage_2sigma = np.sum(within_2sigma) / len(heading_error_normalized) * 100
        
        # 计算误差指标
        mean_error = np.mean(heading_error_normalized)
        std_error = np.std(heading_error_normalized)
        max_error = np.max(np.abs(heading_error_normalized))
        rms_error = np.sqrt(np.mean(heading_error_normalized**2))
    else:
        percentage_1sigma = 0
        percentage_2sigma = 0
        mean_error = 0
        std_error = 0
        max_error = 0
        rms_error = 0
    
    # ============== 绘图 ==============
    fig, axes = plt.subplots(2, 1, figsize=(14, 10), sharex=True)
    
    # --- 上图：航向角对比 ---
    ax1 = axes[0]
    
    ax1.plot(uwb_t, uwb_heading_processed, 'b-', linewidth=2.5, 
             label='UWB Heading (Reference)', alpha=0.9, zorder=10)
    
    ax1.plot(ekf_t, ekf_heading_aligned, 'r-', linewidth=2.0, 
             label='EKF Heading (Aligned)', alpha=0.9, zorder=9)
    
    # ±1σ 不确定性区域
    ax1.fill_between(ekf_t, 
                     np.array(ekf_heading_aligned) - ekf_heading_std_deg, 
                     np.array(ekf_heading_aligned) + ekf_heading_std_deg, 
                     color='green', alpha=0.2, label='±1σ Uncertainty', zorder=5)
    
    # ±2σ 边界线
    ax1.plot(ekf_t, np.array(ekf_heading_aligned) + 2*ekf_heading_std_deg, 
             'g--', linewidth=0.8, alpha=0.3, label='±2σ Boundary', zorder=8)
    ax1.plot(ekf_t, np.array(ekf_heading_aligned) - 2*ekf_heading_std_deg, 
             'g--', linewidth=0.8, alpha=0.3, zorder=8)
    
    ax1.set_ylabel('Wall Heading Angle [°]', fontsize=12)
    ax1.set_title('Wall-Climbing Robot: Heading Comparison (UWB vs EKF)\n'
                  '墙面爬行机器人航向角对比（使用 Pitch 表征墙面偏航）', 
                  fontsize=14, fontweight='bold')
    ax1.grid(True, alpha=0.3, linestyle='--')
    ax1.legend(fontsize=10, loc='upper right')
    
    # 统计信息框
    stats_text = (f'Error Statistics:\n'
                  f'Mean: {mean_error:.2f}°\n'
                  f'Std: {std_error:.2f}°\n'
                  f'Max: {max_error:.2f}°\n'
                  f'RMS: {rms_error:.2f}°\n\n'
                  f'Within ±1σ: {percentage_1sigma:.1f}%\n'
                  f'Within ±2σ: {percentage_2sigma:.1f}%')
    
    ax1.text(0.02, 0.98, stats_text, transform=ax1.transAxes,
             verticalalignment='top', fontsize=10,
             bbox=dict(boxstyle='round', facecolor='lightgray', alpha=0.9))
    
    # --- 下图：误差曲线 ---
    ax2 = axes[1]
    
    if len(uwb_t) > 1 and len(ekf_t) > 1:
        ax2.plot(ekf_t, heading_error_normalized, 'k-', linewidth=1.5, 
                 label='Heading Error', alpha=0.8)
        
        # ±1σ 和 ±2σ 带
        ax2.fill_between(ekf_t, -ekf_heading_std_deg, ekf_heading_std_deg, 
                         color='green', alpha=0.3, label='±1σ Band')
        ax2.fill_between(ekf_t, -2*ekf_heading_std_deg, -ekf_heading_std_deg, 
                         color='yellow', alpha=0.2, label='±2σ Band')
        ax2.fill_between(ekf_t, ekf_heading_std_deg, 2*ekf_heading_std_deg, 
                         color='yellow', alpha=0.2)
        
        ax2.axhline(y=0, color='gray', linestyle='-', linewidth=0.5)
    
    ax2.set_xlabel('Time [s]', fontsize=12)
    ax2.set_ylabel('Heading Error [°]', fontsize=12)
    ax2.set_title('Heading Error with Covariance Bounds (误差与协方差边界)', fontsize=12)
    ax2.grid(True, alpha=0.3, linestyle='--')
    ax2.legend(fontsize=10, loc='upper right')
    
    plt.tight_layout()
    
    # 保存图片
    target_dir = '/root/ros2_ws/figures/ang_covariance_plot'
    os.makedirs(target_dir, exist_ok=True)
    
    bag_name = os.path.basename(os.path.normpath(bag_directory))
    output_file = os.path.join(target_dir, f'wall_heading_{bag_name}.png')
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    
    print(f"图片已保存: {output_file}")
    print(f"数据点数: UWB={len(uwb_t)}, EKF={len(ekf_t)}")
    print(f"\n=== 误差统计 ===")
    print(f"均值误差: {mean_error:.2f}°")
    print(f"标准差: {std_error:.2f}°")
    print(f"最大误差: {max_error:.2f}°")
    print(f"RMS误差: {rms_error:.2f}°")
    print(f"落在 ±1σ 内: {percentage_1sigma:.1f}%")
    print(f"落在 ±2σ 内: {percentage_2sigma:.1f}%")
    
    plt.show()


if __name__ == '__main__':
    if len(sys.argv) != 2:
        print("使用方法: python3 ang_covariance_plotter_hull.py <bag_directory>")
        print("示例: python3 ang_covariance_plotter_hull.py /path/to/rosbag_folder")
        sys.exit(1)
    
    plot_wall_heading_comparison(sys.argv[1])
