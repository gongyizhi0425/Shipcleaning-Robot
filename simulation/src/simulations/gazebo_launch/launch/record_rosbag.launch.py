import os
import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.substitutions import FindPackageShare
from datetime import datetime

def generate_launch_description():
    # Package Share Directory finden
    package_dir = FindPackageShare('gazebo_launch').find('gazebo_launch')
    config_path = os.path.join(package_dir, 'config', 'rosbag_config.yaml')
    
    # YAML Datei laen
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)
    
    params = config['recording']['ros__parameters']
    topics = params['topics']
    
    # Zeitstempel für Dateinamen
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    
    # ROS Bag Prozess - IM AKTUELLEN ARBEITSVERZEICHNIS wie view_frames
    record_process = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '--storage', params['storage'],
            '--compression-mode', params['compression'],
            '-o', f"rosbag_{timestamp}"  # Relativer Pfad - wird im aktuellen Verzeichnis erstellt
        ] + topics,
        output='screen',
        shell=False
    )
    
    return LaunchDescription([
        record_process
    ])