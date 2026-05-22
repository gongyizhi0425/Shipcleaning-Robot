#!/usr/bin/env python3
import os
import yaml
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from datetime import datetime

# =========================
# USER-EDITABLE VARIABLES  
# =========================
MAP = "map"         
mission = "unit"     
controller = "false" 

# PNG template (mission + timestamp wird im helper eingesetzt)
out_path_template = "/root/ros2_ws/src/covariance/covariance_{mission}_{timestamp}.png"

def generate_launch_description():
    ld = LaunchDescription()
    
    nav_share = get_package_share_directory("navigation")
    mentor_share = get_package_share_directory("mentorpi_description") 
    controller_share = get_package_share_directory("controller")
    
    # ROS Bag Config laden
    package_dir = FindPackageShare('bringup').find('bringup')
    config_path = os.path.join(package_dir, 'config', 'rosbag_config.yaml')
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)
    
    params = config['recording']['ros__parameters']
    topics = params['topics']
    
    # Zeitstempel für Dateinamen
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    
    # Navigation bringup (map parametrisiert) - erst NACH Bag-Play
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, "launch", "navigation.launch.py")
        ),
        launch_arguments={
            "use_teb": controller,
            "map": MAP,    
        }.items(),
    )

    # ROS Bag Recording mit sauberem Shutdown
    record_rosbag = ExecuteProcess(
        cmd=[
            'bash', '-c', 
            f"trap 'exit 0' SIGINT SIGTERM; ros2 bag record --storage {params['storage']} --compression-mode {params['compression']} -o /root/ros2_ws/rosbags/rosbag_{timestamp} {' '.join(topics)}"
        ],
        output='screen'
    )

    # Starte Node, der dauerhaft false auf /HIL_uwb_pose publiziert
    HIL_uwb_pose = ExecuteProcess(
        cmd=[
            'python3',
            os.path.join(mentor_share, "src", "uwb_pose_disabler_node.py")
        ],
        output='screen',
    )

    # Pfad-Visualizer (Marker + Path für /odom und /uwb_pose_viz)
    path_viz = ExecuteProcess(
        cmd=[
            "python3", 
            os.path.join(mentor_share, "rviz", "path_visualizer.py"),
            "--odom_topic", "/odometry/filtered",
            "--uwb_pose_topic", "/uwb_pose_viz",
        ],
        output="screen",
    )

    # Kovarianz-Visualizer (Ellipsoid/2D-Ellipse alle 5s)
    cov_viz = ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(mentor_share, "rviz", "covariance_visualizer.py"),
            "--ekf_config", os.path.join(controller_share, "config", "ekf_global.yaml"),
            "--odom_topic", "/odometry/filtered",
        ],
        output="screen",
    )

    # Rosbag play
    bag_play = ExecuteProcess(
        cmd=[
            "ros2", "bag", "play", "rosbags/unit_square_test/",
            "--topics", "/controller/cmd_vel"
        ],
        output="screen",
    )

    rviz_navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, "launch", "rviz_navigation.launch.py")
        ),
    )

    # Screenshot nach Navigation-Start
    capture_png = ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(mentor_share, "rviz", "covariance_png_creator.py"),
            "--out_path_template", out_path_template,
            "--mission", mission,
        ],
        output="screen",
    )

    # Graceful Shutdown Handler
    def shutdown_rosbag():
        print("Shutting down ROS Bag gracefully...")
        import subprocess
        # Nur ros2 bag record Prozesse beenden
        subprocess.run(['pkill', '-f', 'ros2 bag record --storage'], capture_output=True)

    # Shutdown-Handler registrieren
    ld.add_action(RegisterEventHandler(
        OnShutdown(on_shutdown=[shutdown_rosbag])
    ))

    # Alle Actions zur Launch Description hinzufügen
    #ld.add_action(TimerAction(period=2.0, actions=[navigation_launch]))
    #ld.add_action(TimerAction(period=5.0, actions=[path_viz, cov_viz]))
    ld.add_action(TimerAction(period=8.0, actions=[record_rosbag]))
    ld.add_action(TimerAction(period=8.5, actions=[HIL_uwb_pose]))
    ld.add_action(TimerAction(period=10.0, actions=[bag_play]))
    #ld.add_action(TimerAction(period=20.0, actions=[rviz_navigation_launch]))
    #ld.add_action(TimerAction(period=60.0, actions=[capture_png]))

    return ld