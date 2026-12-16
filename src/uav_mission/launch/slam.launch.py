"""Cartographer 2D SLAM: /scan + /odometry -> /map and the TF map -> odom.

Based on ardupilot_ros/ardupilot_cartographer/launch/cartographer.launch.py
(https://github.com/ArduPilot/ardupilot_ros); the configuration is the one of this package.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Cartographer node and the occupancy grid publisher."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_resolution = LaunchConfiguration('map_resolution')
    config_directory = PathJoinSubstitution([FindPackageShare('uav_mission'), 'config'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_resolution', default_value='0.05',
                              description='Occupancy grid cell size, m.'),
        DeclareLaunchArgument('map_publish_period', default_value='1.0',
                              description='Occupancy grid publishing period, s.'),
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-configuration_directory', config_directory,
                       '-configuration_basename', 'cartographer.lua'],
            remappings=[('odom', '/odometry'), ('scan', '/scan')],
            output='screen',
        ),
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-resolution', map_resolution,
                       '-publish_period_sec', LaunchConfiguration('map_publish_period')],
            output='screen',
        ),
    ])
