import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition

def generate_launch_description():
    # Determine the path to the description package
    compiled = os.environ.get('need_compile', 'False')
    
    if compiled == 'True':
        mentorpi_description_path = get_package_share_directory('mentorpi_description')
        navigation_package_path = get_package_share_directory('navigation')
    else:
        # Fallback for source run
        ws_path = os.environ.get('ROS_WORKSPACE', '/root/ros2_ws')
        mentorpi_description_path = os.path.join(ws_path, 'src/simulations/mentorpi_description')
        navigation_package_path = os.path.join(ws_path, 'src/navigation')

    urdf_path = os.path.join(mentorpi_description_path, 'urdf/mentorpi.xacro')
    # Use Navigation RViz config
    rviz_config_file = os.path.join(navigation_package_path, 'rviz/navigation.rviz')

    # Launch Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    use_gui = LaunchConfiguration('use_gui', default='true')

    # Robot Description (URDF)
    robot_description = ParameterValue(Command(['xacro ', urdf_path]), value_type=str)

    # Robot State Publisher
    # Publishes the TF tree based on the URDF and joint states
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time
        }]
    )

    # Joint State Publisher GUI
    # Allows you to move the joints using a GUI slider
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=IfCondition(use_gui)
    )

    # RViz2 with Nav config
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'use_gui',
            default_value='true',
            description='Start joint_state_publisher_gui for manual joint control'),

        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])
