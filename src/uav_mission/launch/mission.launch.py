"""Mission: Cartographer SLAM, the five mission nodes and the scenario nodes (NFR-1).

Usage:
  ros2 launch uav_mission mission.launch.py scenario_file:=<path> output_root:=<dir>
      [overrides_file:=<path>]
Parameters: config/mission.yaml, then the scenario file, then the overrides file (e.g. the
obstacle coordinates given on the command line of run_mission.sh); later files override
keys. The scenario nodes (obstacle_placer, sensor_relay) do nothing unless the scenario
defines obstacles or sensor dropouts. The launch ends when the logger has written the journal.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler,
    TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PACKAGE = 'uav_mission'
# Real seconds the launch waits after mission_manager exits before shutting down (the logger
# normally finishes the journal and exits first; this only ends a run whose logger is stuck).
MANAGER_EXIT_GRACE_S = 10.0
MISSION_NODES = ('mission_manager', 'planner', 'path_follower', 'safety_monitor',
                 'obstacle_placer', 'sensor_relay')


def generate_launch_description():
    """SLAM, mission nodes, shutdown of everything after the logger exits."""
    share = FindPackageShare(PACKAGE)
    default_scenario = PathJoinSubstitution([share, 'config', 'scenarios', 't2_route.yaml'])
    no_overrides = PathJoinSubstitution([share, 'config', 'no_overrides.yaml'])
    parameters = [
        PathJoinSubstitution([share, 'config', 'mission.yaml']),
        LaunchConfiguration('scenario_file'),
        LaunchConfiguration('overrides_file'),
        {'use_sim_time': True, 'logging.output_root': LaunchConfiguration('output_root')},
    ]
    logger = Node(package=PACKAGE, executable='mission_logger', name='mission_logger',
                  parameters=parameters, output='screen')
    nodes = [Node(package=PACKAGE, executable=name, name=name, parameters=parameters,
                  output='screen') for name in MISSION_NODES]
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch',
                                                            'slam.launch.py'])),
        condition=IfCondition(LaunchConfiguration('with_slam')))
    return LaunchDescription([
        DeclareLaunchArgument('scenario_file', default_value=default_scenario,
                              description='Scenario parameter file (config/scenarios).'),
        DeclareLaunchArgument('overrides_file', default_value=no_overrides,
                              description='Parameter file applied after the scenario.'),
        DeclareLaunchArgument('output_root', default_value='experiments',
                              description='Root directory of the run journals.'),
        DeclareLaunchArgument('with_slam', default_value='true',
                              description='Start Cartographer.'),
        slam,
        logger,
        *nodes,
        # The logger exits after writing the journal, which ends the run. The manager exits
        # at the same moment of a normal end, so its exit only ends the run after a grace
        # period: a manager that died early must not leave the run hanging, but a shutdown
        # sent at once would interrupt the logger while it writes the files.
        RegisterEventHandler(OnProcessExit(target_action=logger, on_exit=[
            EmitEvent(event=Shutdown(reason='mission_logger exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=nodes[0], on_exit=[
            TimerAction(period=MANAGER_EXIT_GRACE_S, actions=[
                EmitEvent(event=Shutdown(reason='mission_manager exited'))])])),
    ])
