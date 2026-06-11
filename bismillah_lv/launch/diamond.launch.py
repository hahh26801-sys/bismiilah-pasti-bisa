from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='bismillah_lv',
            executable='master_node',
            name='master_node',
            output='screen',
            emulate_tty=True,
        ),
    ])
