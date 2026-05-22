import os
import signal
import subprocess
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, OpaqueFunction
from launch.event_handlers import OnShutdown
from launch_ros.substitutions import FindPackageShare
from datetime import datetime

def generate_launch_description():
    # Package Share Directory finden
    package_dir = FindPackageShare('bringup').find('bringup')
    config_path = os.path.join(package_dir, 'config', 'rosbag_config.yaml')
    
    # YAML Datei laden
    import yaml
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
            '-o', f"rosbag_{timestamp}" 
        ] + topics,
        output='screen',
        shell=False,
        name='rosbag_record'
    )
    
    # Graceful Shutdown Handler
    def shutdown_rosbag(context):  # Ändere 'event' zu 'context' für Launch-Konvention
        print("[rosbag_launch] Performing graceful shutdown of ROS Bag...")
        try:
            # SIGINT an ros2 bag Prozesse senden (sauberes Beenden)
            subprocess.run(['pkill', '-SIGINT', '-f', 'ros2 bag record'], 
                         timeout=10, check=False)
            print("[rosbag_launch] SIGINT sent to ROS Bag processes")
            
            # Kurz warten damit ROS Bag die WAL Files leeren kann
            import time
            time.sleep(2)
            
            # Falls noch Prozesse laufen: SIGTERM
            result = subprocess.run(['pgrep', '-f', 'ros2 bag record'], 
                                  capture_output=True, text=True)
            if result.returncode == 0:
                print("[rosbag_launch] Some processes still running, sending SIGTERM")
                subprocess.run(['pkill', '-f', 'ros2 bag record'], 
                             timeout=5, check=False)
                
        except Exception as e:
            print(f"[rosbag_launch] Error during shutdown: {e}")
    
    # Event Handler für Shutdown registrieren
    shutdown_handler = RegisterEventHandler(
        OnShutdown(on_shutdown=[
            OpaqueFunction(function=shutdown_rosbag)  # Funktion in OpaqueFunction wrappen
        ])
    )
    
    return LaunchDescription([
        record_process,
        shutdown_handler
    ])