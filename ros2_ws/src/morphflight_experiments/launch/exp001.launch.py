from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('morphflight_experiments')
    config = os.path.join(pkg_share, 'config', 'vector_pendulum.yaml')
    exp_yaml = os.path.expanduser('~/MorphFlightLab/experiments/vector_pendulum/exp001.yaml')
    runner = os.path.join(
        get_package_prefix('morphflight_experiments'),
        'lib', 'morphflight_experiments', 'run_experiment.py'
    )

    sim_node = Node(
        package='morphflight_bridge',
        executable='vector_pendulum_node',
        name='vector_pendulum_node',
        output='screen',
        parameters=[config],
    )

    runner_proc = ExecuteProcess(
        cmd=['python3', runner, '--yaml', exp_yaml],
        output='screen',
    )

    return LaunchDescription([
        sim_node,
        TimerAction(period=2.0, actions=[runner_proc]),
    ])


def get_package_prefix(pkg):
    from ament_index_python.packages import get_package_prefix as gpp
    return gpp(pkg)
