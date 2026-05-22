import os

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = get_package_share_directory('opennav_coverage_wowbao')
    params_file = os.path.join(pkg_share, 'config', 'wowbao_params.yaml')

    container = ComposableNodeContainer(
        name='coverage_server_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='opennav_coverage',
                plugin='opennav_coverage::CoverageServer',
                name='coverage_server',
                parameters=[params_file],
            ),
        ],
        output='screen',
    )

    return LaunchDescription([container])
