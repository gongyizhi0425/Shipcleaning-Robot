import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.conditions import IfCondition
from nav2_common.launch import ReplaceString
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, TimerAction, OpaqueFunction

def launch_setup(context):
    compiled = os.environ['need_compile']
    namespace = LaunchConfiguration('namespace', default='')
    use_namespace = LaunchConfiguration('use_namespace', default='false').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    enable_odom = LaunchConfiguration('enable_odom', default='true')
    map_frame = LaunchConfiguration('map_frame', default='map')
    odom_frame = LaunchConfiguration('odom_frame', default='odom')
    base_frame = LaunchConfiguration('base_frame', default='base_footprint')
    imu_frame = LaunchConfiguration('imu_frame', default='imu_link')
    frame_prefix = LaunchConfiguration('frame_prefix', default='')

    namespace_arg = DeclareLaunchArgument('namespace', default_value=namespace)
    use_namespace_arg = DeclareLaunchArgument('use_namespace', default_value=use_namespace)
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value=use_sim_time)
    enable_odom_arg = DeclareLaunchArgument('enable_odom', default_value=enable_odom)
    map_frame_arg = DeclareLaunchArgument('map_frame', default_value=map_frame)
    odom_frame_arg = DeclareLaunchArgument('odom_frame', default_value=odom_frame)
    base_frame_arg = DeclareLaunchArgument('base_frame', default_value=base_frame)
    imu_frame_arg = DeclareLaunchArgument('imu_frame', default_value=imu_frame)
    frame_prefix_arg = DeclareLaunchArgument('frame_prefix', default_value=frame_prefix)

    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
    else:
        ws_path = os.environ.get('ROS_WORKSPACE', '/root/ros2_ws')
        peripherals_package_path = os.path.join(ws_path, 'src/peripherals')
        controller_package_path = os.path.join(ws_path, 'src/driver/controller')


    motion_model_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(controller_package_path, 'launch/motion_model.launch.py')
        ]),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': use_namespace,
            'imu_frame': imu_frame,
            'frame_prefix': frame_prefix,
            'base_frame': base_frame,
            'odom_frame': odom_frame
        }.items()
    )

    imu_filter_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(peripherals_package_path, 'launch/imu_filter.launch.py')
        ])
    )

    if use_namespace == 'false':
        ekf_param = ReplaceString(source_file=os.path.join(controller_package_path, 'config/ekf.yaml'), replacements={'namespace/': ''})
    else:
        ekf_param = ReplaceString(source_file=os.path.join(controller_package_path, 'config/ekf.yaml'), replacements={"namespace/": (namespace, '/')})
    
    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_param, {'use_sim_time': use_sim_time}],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('odometry/filtered', 'odom'),
            ('cmd_vel', 'controller/cmd_vel')
        ],
        condition=IfCondition(enable_odom),
    )


    # === NEW NODE 3: Your NEW Global EKF ===
    # (This uses ekf_global.yaml)
    global_ekf_param = ReplaceString(
        source_file=os.path.join(controller_package_path, 'config/ekf_global.yaml'),
        replacements={} # No replacements needed, but this finds the file
    )

    global_ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_global', # A new, unique name
        output='screen',
        parameters=[global_ekf_param, {'use_sim_time': use_sim_time}],
        # No remapping needed, it will publish the map->odom TF
    )
    # 1. The Actuator (Moves the hardware)
    motor_driver_node = Node(
        package='controller',
        executable='motor_driver', # Make sure to add entry point in setup.py!
        name='motor_driver',
        output='screen',
        # Pass legacy params if needed
        parameters=[
            os.path.join(controller_package_path, 'config/calibrate_params.yaml'),
            os.path.join(controller_package_path, 'config/physical_static.yaml')
        ]
    )

    # Auto Init Pose Node
    auto_init_pose_node = Node(
        package='controller',
        executable='auto_init_pose',
        name='auto_init_pose',
        output='screen'
    )




    return [
        namespace_arg,
        use_namespace_arg,
        use_sim_time_arg,
        enable_odom_arg,
        odom_frame_arg,
        base_frame_arg,
        map_frame_arg,
        imu_frame_arg,
        frame_prefix_arg,
        imu_filter_launch,
        motion_model_launch,
        ekf_filter_node,
        global_ekf_filter_node,
        motor_driver_node,
        auto_init_pose_node,
    ]

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

if __name__ == '__main__':
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
