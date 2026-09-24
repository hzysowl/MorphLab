from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('morphflight_experiments')
    config = os.path.join(pkg_share, 'config', 'vector_pendulum.yaml')

    return LaunchDescription([
        Node(
            package='morphflight_bridge',
            executable='vector_pendulum_node',
            name='vector_pendulum_node',
            output='screen',
            parameters=[config],
        ),
    ])