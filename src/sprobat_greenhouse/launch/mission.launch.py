"""Launch the boustrophedon mission node against an already-running
greenhouse_bringup.launch.py.

    ros2 launch sprobat_greenhouse mission.launch.py
    ros2 launch sprobat_greenhouse mission.launch.py waypoints_file:=/path/to/other.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('sprobat_greenhouse')
    default_waypoints = os.path.join(pkg_share, 'config', 'waypoints.yaml')

    waypoints_file = LaunchConfiguration('waypoints_file')
    row_retries = LaunchConfiguration('row_retries')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('waypoints_file', default_value=default_waypoints),
        DeclareLaunchArgument('row_retries', default_value='1',
                               description='Extra attempts on a waypoint before skipping its row.'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='sprobat_greenhouse',
            executable='mission_node',
            name='mission_node',
            output='screen',
            parameters=[{
                'waypoints_file': waypoints_file,
                'row_retries': row_retries,
                'use_sim_time': use_sim_time,
            }],
        ),
    ])
