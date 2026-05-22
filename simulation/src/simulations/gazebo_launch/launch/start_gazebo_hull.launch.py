import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution 
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node  
from ament_index_python.packages import get_package_share_directory
from gazebo_launch.render_sdf_hull import render_sdf_hull
from launch.conditions import IfCondition, UnlessCondition

def generate_launch_description():

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Headless-Modus aktivieren'
    )
    
    try:
        # Execute rendering
        result = render_sdf_hull()
        if result == 0:
            print("✓ SDF successfully rendered!")
        else:
            print("✗ Warning: SDF rendering returned non-zero status")
    except Exception as e:
        print(f"✗ Error rendering SDF: {e}")
        print("Continuing with existing wowbao.sdf...")
    
    # World and config file path
    simulations_pkg_path = get_package_share_directory('gazebo_launch')
    world_file = os.path.join(simulations_pkg_path, 'worlds', 'hull.world')
    bridge_file = os.path.join(simulations_pkg_path, 'config', 'bridge_hull.yaml')
    pose_filter = os.path.join(simulations_pkg_path, 'config', 'pose_filter.py')
    pose_filter_viz = os.path.join(simulations_pkg_path, 'config', 'pose_filter_viz.py')
    odometry_transformer = os.path.join(simulations_pkg_path, 'config', 'odom_raw_covariance.py')
    imu_corrected_transformer = os.path.join(simulations_pkg_path, 'config', 'imu_corrected_covariance.py')
    apply_downward_force_node = os.path.join(simulations_pkg_path, 'config', 'apply_downward_force.py')
    fix_tf_node = os.path.join(simulations_pkg_path, 'config', 'fix_tf_frame.py')
    
    gazebo_headless = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('headless')),
        cmd=['ign', 'gazebo', '-r', '-s', '--headless-rendering', world_file],
        output='screen',
        shell=False
    )
    
    gazebo_normal = ExecuteProcess(
        condition=UnlessCondition(LaunchConfiguration('headless')),
        cmd=['ign', 'gazebo', '-r', world_file],
        output='screen',
        shell=False
    )
    
    # Weitere Nodes hier hinzufügen (z.B. ROS2-Bridge)
    bridge_node = Node(
        package='ros_ign_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'
        ],
        output='screen'
    )
    
    # Gazebo/Ros2 bridge starten
    bridge_process = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
            '--ros-args', '-p', f'config_file:={bridge_file}'
        ],
        output='screen'
    )

    # Starte die ros_gz_bridge für cmd_vel_sim
    ros_gz_bridge_cmd_vel_sim = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='cmd_vel_sim_bridge',
        arguments=['/cmd_vel_sim@geometry_msgs/msg/Twist]ignition.msgs.Twist'],
        output='screen'
    )   
    
    # Start Nodes



# 1. 启动 TF 修复节点


    clock_bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    output='screen'
)



    apply_downward_force_node = Node(
        package='gazebo_launch',
        executable='apply_downward_force', 
        name='apply_downward_force_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    
    )
    
    motor_edge_node = Node(
        package='gazebo_launch',
        executable='motor_edge_node', 
        name='motor_edge_node',
        output='screen',
    )

    pose_filter = Node(
        package='gazebo_launch',
        executable='pose_filter', 
        name='pose_filter',
        output='screen',
    )

    pose_filter_viz = Node(
        package='gazebo_launch',
        executable='pose_filter_viz', 
        name='pose_filter_viz',
        output='screen',
    )

    imu_corrected_covariance = Node(
        package='gazebo_launch',
        executable='imu_corrected_covariance', 
        name='imu_corrected_covariance',
        output='screen',
    )

    odom_raw_covariance = Node(
        package='gazebo_launch',
        executable='odom_raw_covariance', 
        name='odom_raw_covariance',
        output='screen',
    )

    # include wowbao_description launch file
    other_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('wowbao_description'),  # Name des anderen Packages
                'launch',
                'display_gazebo_hull.launch.py'       # Name des Launch-Files
            ])
        ])
    )
    
    
    return LaunchDescription([
        headless_arg,
        gazebo_headless,
        gazebo_normal,
        bridge_process,
        ros_gz_bridge_cmd_vel_sim,
        motor_edge_node,
        pose_filter,
        pose_filter_viz,
        imu_corrected_covariance,
        other_launch,
        clock_bridge,
        apply_downward_force_node
        
    ])
