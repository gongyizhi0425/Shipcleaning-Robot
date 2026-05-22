import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource

def launch_setup(context):
    # This logic checks if the code was compiled (installed) or is running from source
    # It's good practice to keep this, as it makes your launch file more flexible
    compiled = os.environ.get('need_compile', 'False') # Default to 'False' if env var not set
    if compiled == 'True':
        controller_package_path = get_package_share_directory('controller')
        peripherals_package_path = get_package_share_directory('peripherals')
    else:
        # These paths will be used inside your Docker container (e.g., /root/ros2_ws/src/...)
        # We should make them relative to the install space to be more robust
        ws_path = os.environ.get('ROS_WORKSPACE', '/root/ros2_ws') 
        controller_package_path = os.path.join(ws_path, 'src/driver/controller')
        peripherals_package_path = os.path.join(ws_path, 'src/peripherals')

    # CORE: Motor control, IMU, hardware interface
    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
    )

    # --- LIDAR REMOVED ---
    # CORE: Lidar for navigation
    # lidar_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(peripherals_package_path, 'launch/lidar.launch.py')),
    # )

    # KEEP: Web interface
    rosbridge_websocket_launch = ExecuteProcess(
            cmd=['ros2', 'launch', 'rosbridge_server', 'rosbridge_websocket_launch.xml'],
            output='screen'
        )

    web_video_server_node = Node(
        package='web_video_server',
        executable='web_video_server',
        output='screen',
    )

    # KEEP: Startup check
    startup_check_node = Node(
        package='bringup',
        executable='startup_check',
        output='screen',
    )

    # CORE: Initial pose (Part of controller)
    init_pose_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(controller_package_path, 'launch/init_pose.launch.py')),
        launch_arguments={
            'namespace': '',  
            'use_namespace': 'false',
            'action_name': 'init',
        }.items(),
    )

    # CORE: Joystick control
    joystick_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(peripherals_package_path, 'launch/joystick_control.launch.py')),
    )

    set_use_sim_node = Node(
        package='bringup',
        executable='set_use_sim_node',
        name='set_use_sim_node',
        output='screen'
    )

    # UWB LinkTrack launch
    nlink_package_path = os.path.join(
        os.environ.get('ROS_WORKSPACE', '/root/ros2_ws'),
        'src/nlink_parser_ros2/nlink_parser_ros2'
    )
    linktrack_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nlink_package_path, 'launch/linktrack.launch.py')),
    )

    # UWB Pose Converter 
    uwb_pose_converter_node = Node(
        package='nlink_parser_ros2',
        executable='uwb_pose_converter',
        name='uwb_pose_converter',
        output='screen',
        parameters=[{
            'tag_id': 0,
            'frame_id': 'map',
            'position_covariance': 0.1,  
            'orientation_covariance': 999999.0,  
        }]
    )

    # This list defines all the nodes and launch files that will be started
    return [
            startup_check_node,
            controller_launch,
            # lidar_launch,  # <-- Removed Lidar
            rosbridge_websocket_launch,
            web_video_server_node,
            joystick_control_launch,
            init_pose_launch,
            set_use_sim_node,
            linktrack_launch,
            TimerAction(period=2.0, actions=[uwb_pose_converter_node]),  # Start after linktrack
            ]

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

# These lines allow the script to be run directly, which is good for testing
if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
