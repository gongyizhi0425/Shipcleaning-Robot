import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, TimerAction
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory('opennav_coverage_wowbao')
    script = os.path.join(pkg, 'scripts', 'compute_coverage_client.py')
    out_path = '/root/ros2_ws/src/maps/fcpp.yaml'

    return LaunchDescription([
        # Ziel-Datei für den YAML-Export
        SetEnvironmentVariable('FCPP_OUTPUT', out_path),

        # 1) CoverageServer CONFIGURE (Transition ID 1)
        TimerAction(
            period=8.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'ros2', 'service', 'call',
                        '/coverage_server/change_state',
                        'lifecycle_msgs/srv/ChangeState',
                        '{transition: {id: 1}}'
                    ],
                    output='screen'
                )
            ]
        ),

        # 2) CoverageServer ACTIVATE (Transition ID 3)
        TimerAction(
            period=12.5,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'ros2', 'service', 'call',
                        '/coverage_server/change_state',
                        'lifecycle_msgs/srv/ChangeState',
                        '{transition: {id: 3}}'
                    ],
                    output='screen'
                )
            ]
        ),

        # 3) Danach den Compute-/Viz-Client starten
        TimerAction(
            period=20.0,
            actions=[
                ExecuteProcess(
                    cmd=['python3', script],
                    output='screen'
                )
            ]
        ),
    ])

