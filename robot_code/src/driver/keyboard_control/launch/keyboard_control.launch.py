from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='keyboard_control',
            executable='keyboard_control',
            name='keyboard_control',
            output='screen',
            emulate_tty=True,  # Wichtig für Terminal-Interaktion
            shell=True        # Erlaubt Shell-Funktionalität
        ),
    ])