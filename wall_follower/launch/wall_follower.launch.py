import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('wall_follower'), 'config', 'params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('namespace', default_value='',
                              description='Robot namespace, e.g. robot1 if topics are /robot1/scan'),
        DeclareLaunchArgument('run_label', default_value='run'),
        Node(
            package='wall_follower',
            executable='wall_follower_node',
            name='wall_follower',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'run_label': LaunchConfiguration('run_label')},
            ],
        ),
    ])
