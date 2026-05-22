import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    TimerAction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Launch-Args
    use_teb = LaunchConfiguration("use_teb", default="false")
    map_arg = LaunchConfiguration("map", default="map")

    nav_pkg = get_package_share_directory("navigation")
    wowbao_pkg = get_package_share_directory("opennav_coverage_wowbao")

    nav_launch = os.path.join(nav_pkg, "launch", "navigation.launch.py")
    rviz_launch = os.path.join(nav_pkg, "launch", "rviz_navigation.launch.py")
    cov_srv_launch = os.path.join(wowbao_pkg, "launch", "coverage_server.launch.py")
    fcpp_launch = os.path.join(wowbao_pkg, "launch", "fcpp_wowbao.launch.py")

    return LaunchDescription([

        # Übergabeargs
        DeclareLaunchArgument("use_teb", default_value="false"),
        DeclareLaunchArgument("map", default_value="map"),

        # 1) Nav2 (mit args + log_level, falls der Sub-Launch das unterstützt)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_launch),
            launch_arguments={
                "use_teb": use_teb,
                "map": map_arg
            }.items()
        ),

        # 2) RViz (bleibt leise, wenn ENV geerbt wird; sonst separat mit --ros-args)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(rviz_launch)),

        # 3) CoverageServer
        IncludeLaunchDescription(PythonLaunchDescriptionSource(cov_srv_launch)),

        # 3.1) CoverageServer konfigurieren & aktivieren (ohne Kommandoecho)
        TimerAction(
            period=2.0,
            actions=[ExecuteProcess(
                cmd=["ros2", "lifecycle", "set", "/coverage_server", "configure"],
                output="screen",
                log_cmd=False
            )]
        ),
        TimerAction(
            period=4.0,
            actions=[ExecuteProcess(
                cmd=["ros2", "lifecycle", "set", "/coverage_server", "activate"],
                output="screen",
                log_cmd=False
            )]
        ),

        # 4) FCPP-Client
        TimerAction(
            period=10.0,
            actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(fcpp_launch))]
        ),
    ])
