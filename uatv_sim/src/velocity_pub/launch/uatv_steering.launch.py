from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='velocity_pub',
            executable='uatv_steering.py',
            name='uatv_steering',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])
