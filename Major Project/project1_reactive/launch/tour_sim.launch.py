"""
Launch an adaptive tour in Gazebo (major project).

Starts the Project 1 simulation in the tour building (worlds/tour_building.sdf,
generated from config/building.yaml), spawns the robot at the building's spawn
pose, and adds the tour manager and, optionally, the disruption injector.

For example:

  ros2 launch project1_reactive tour_sim.launch.py policy:=adaptive budget_min:=30 seed:=102
  ros2 launch project1_reactive tour_sim.launch.py policy:=fixed budget_min:=30 seed:=102
  ros2 launch project1_reactive tour_sim.launch.py use_injector:=false

The tour clock runs time_scale (3) times faster than the wall clock, so a
30-minute tour takes 10 minutes. Logs go to ~/tour_logs.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    """Build the launch description."""
    pkg = get_package_share_directory('project1_reactive')
    building_file = os.path.join(pkg, 'config', 'building.yaml')
    tour_params = os.path.join(pkg, 'config', 'tour_params.yaml')
    with open(building_file, encoding='utf-8') as f:
        building = yaml.safe_load(f)
    spawn = building.get('spawn', building['entrance'])

    arguments = [
        DeclareLaunchArgument('policy', default_value='adaptive',
                              choices=['adaptive', 'fixed', 'naive']),
        DeclareLaunchArgument('budget_min', default_value='30.0',
                              description='Tour length in tour minutes'),
        DeclareLaunchArgument('seed', default_value='101',
                              description='Disruption seed (same as the headless runs)'),
        DeclareLaunchArgument('use_injector', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('spawn_crowds', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('use_rviz', default_value='true', choices=['true', 'false']),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'project1.launch.py')),
        launch_arguments=[
            ('world', 'tour_building'),
            ('x', str(spawn['x'])),
            ('y', str(spawn['y'])),
            ('yaw', str(spawn.get('yaw', 0.0))),
            ('use_rviz', LaunchConfiguration('use_rviz')),
        ])

    tour_nodes = TimerAction(period=8.0, actions=[
        Node(package='project1_reactive', executable='tour_manager', name='tour_manager',
             output='screen',
             parameters=[tour_params, {
                 'building_file': building_file,
                 'policy': LaunchConfiguration('policy'),
                 'budget_min': LaunchConfiguration('budget_min'),
                 'seed': LaunchConfiguration('seed'),
                 'start_x': float(spawn['x']),
                 'start_y': float(spawn['y']),
                 'start_yaw': float(spawn.get('yaw', 0.0)),
             }]),
        Node(package='project1_reactive', executable='disruption_injector',
             name='disruption_injector', output='screen',
             parameters=[tour_params, {
                 'building_file': building_file,
                 'seed': LaunchConfiguration('seed'),
                 'budget_min': LaunchConfiguration('budget_min'),
                 'spawn_crowds': LaunchConfiguration('spawn_crowds'),
             }],
             condition=IfCondition(LaunchConfiguration('use_injector'))),
    ])

    return LaunchDescription(arguments + [simulation, tour_nodes])
