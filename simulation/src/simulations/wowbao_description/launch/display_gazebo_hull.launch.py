import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration, Command


def generate_launch_description():
    # Load sim_params.yaml
    gazebo_launch_dir = get_package_share_directory('gazebo_launch')
    sim_params_path = os.path.join(gazebo_launch_dir, 'config', 'sim_params_hull.yaml')
    with open(sim_params_path, 'r') as f:
        sim_params = yaml.safe_load(f)
    spawn_defaults = sim_params.get('gazebo_launch', {})
    spawn_x_default = str(spawn_defaults.get('spawn_x', -0.5))
    spawn_y_default = str(spawn_defaults.get('spawn_y', 0.5))
    spawn_z_default = str(spawn_defaults.get('spawn_z', 0.5))
    spawn_roll_default = str(spawn_defaults.get('spawn_roll', -2.3562))  # ← 添加
    spawn_pitch_default = str(spawn_defaults.get('spawn_pitch', 0.0))    # ← 添加
    spawn_yaw_default = str(spawn_defaults.get('spawn_yaw', 0.0))

    spawn_delay_default = str(spawn_defaults.get('spawn_delay', 2.0))

    # Launch Arguments
    spawn_x = LaunchConfiguration('spawn_x', default=spawn_x_default)
    spawn_y = LaunchConfiguration('spawn_y', default=spawn_y_default)
    spawn_z = LaunchConfiguration('spawn_z', default=spawn_z_default)
    spawn_roll = LaunchConfiguration('spawn_roll', default=spawn_roll_default)
    spawn_pitch = LaunchConfiguration('spawn_pitch', default=spawn_pitch_default)
    spawn_yaw = LaunchConfiguration('spawn_yaw', default=spawn_yaw_default)     
    spawn_delay = LaunchConfiguration('spawn_delay', default=spawn_delay_default)
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # Argument Definitions
    spawn_x_arg = DeclareLaunchArgument('spawn_x', default_value=spawn_x_default)
    spawn_y_arg = DeclareLaunchArgument('spawn_y', default_value=spawn_y_default)
    spawn_z_arg = DeclareLaunchArgument('spawn_z', default_value=spawn_z_default)
    spawn_roll_arg = DeclareLaunchArgument('spawn_roll', default_value=spawn_roll_default)
    spawn_pitch_arg = DeclareLaunchArgument('spawn_pitch', default_value=spawn_pitch_default)
    spawn_yaw_arg = DeclareLaunchArgument('spawn_yaw', default_value=spawn_yaw_default)
    spawn_delay_arg = DeclareLaunchArgument('spawn_delay', default_value=spawn_delay_default)
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')

    # SDF File Path
    mentorpi_description_package_path = get_package_share_directory('wowbao_description')
    model_path = os.path.join(mentorpi_description_package_path, 'urdf', 'wowbao_hull.sdf')

    # Spawn Entity direkt mit SDF
    spawn_entity = TimerAction(
        period=spawn_delay,
        actions=[Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_mentorpi',
            output='screen',
            arguments=[
                '-name', 'wowbao',
                '-x', spawn_x,
                '-y', spawn_y,
                '-z', spawn_z,
                '-R', spawn_roll,    # Roll
                '-P', spawn_pitch,   # Pitch
                '-Y', spawn_yaw,     # Yaw
                '-file', model_path
            ],
            parameters=[{
                'use_sim_time': use_sim_time
            }]
        )]
    )

    ros_gz_bridge_imu = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="imu_parameter_bridge",
        arguments=["/imu_raw_sim_time@sensor_msgs/msg/Imu@ignition.msgs.IMU",],
        output="screen"
    )

    return LaunchDescription([
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        spawn_yaw_arg,
        spawn_roll_arg,        # ← 添加
        spawn_pitch_arg,
        spawn_delay_arg,
        use_sim_time_arg,
        spawn_entity,
        ros_gz_bridge_imu,
    ])