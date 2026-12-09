"""
Launch an adaptive tour in Gazebo (major project).

Starts the Project 1 simulation in the tour building (worlds/tour_building.sdf,
generated from config/building.yaml), spawns the robot at the building's spawn
pose, and adds the tour manager and, optionally, the disruption injector.

For example:

  ros2 launch project1_reactive tour_sim.launch.py policy:=adaptive budget_min:=30 seed:=102
  ros2 launch project1_reactive tour_sim.launch.py policy:=fixed budget_min:=30 seed:=102
  ros2 launch project1_reactive tour_sim.launch.py use_injector:=false
  ros2 launch project1_reactive tour_sim.launch.py gz_gui:=false   # no Gazebo window

The tour clock runs time_scale (3) times faster than SIMULATION time, so a
30-minute tour takes 10 simulated minutes; if Gazebo runs at 25 % of real
time (see the RTF in Gazebo's corner) that is about 40 real minutes. Logs go
to ~/tour_logs.

Odometry: the simulated Create 3 over-counts turns in place by a few percent
(wheel odometry only), so the heading drifts. The odom_corrector node
republishes /odom with the heading changes divided by ``yaw_scale``
(config/params.yaml, measured with tools/check_odom_drift.py) as
/odom_corrected, which the controller, the mapper and the tour manager use.

RViz (rviz/tour.rviz) shows the building frame "map": a static transform
map -> odom places the odometry origin at the spawn pose, so the view has the
same orientation as Gazebo. The white text line above the building shows the
phase, tour clock, mode and slack; blue discs are planned stops, green ones
visited, grey ones dropped; the orange line is the planned route.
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
    rviz_config = os.path.join(pkg, 'rviz', 'tour.rviz')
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
        DeclareLaunchArgument('gz_gui', default_value='true', choices=['true', 'false'],
                              description='false = Gazebo server only (watch in RViz); '
                                          'more stable under WSL and faster'),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'project1.launch.py')),
        launch_arguments=[
            ('world', 'tour_building'),
            ('x', str(spawn['x'])),
            ('y', str(spawn['y'])),
            ('yaw', str(spawn.get('yaw', 0.0))),
            ('use_rviz', LaunchConfiguration('use_rviz')),
            ('gz_gui', LaunchConfiguration('gz_gui')),
            ('odom_topic', 'odom_corrected'),
            ('rviz_config', rviz_config),
        ])

    odom_corrector = Node(
        package='project1_reactive', executable='odom_corrector', name='odom_corrector',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'params.yaml'), {'use_sim_time': True}])

    # Building frame for RViz: the odometry frame starts at the spawn pose.
    map_to_odom = Node(
        package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
        arguments=['--x', str(spawn['x']), '--y', str(spawn['y']), '--z', '0',
                   '--yaw', str(spawn.get('yaw', 0.0)), '--pitch', '0', '--roll', '0',
                   '--frame-id', 'map', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}])

    tour_nodes = TimerAction(period=8.0, actions=[
        Node(package='project1_reactive', executable='tour_manager', name='tour_manager',
             output='screen',
             parameters=[tour_params, {
                 'use_sim_time': True,             # tour clock follows simulation time
                 'odom_topic': 'odom_corrected',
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
                 'use_sim_time': True,
                 'building_file': building_file,
                 'seed': LaunchConfiguration('seed'),
                 'budget_min': LaunchConfiguration('budget_min'),
                 'spawn_crowds': LaunchConfiguration('spawn_crowds'),
             }],
             condition=IfCondition(LaunchConfiguration('use_injector'))),
    ])

    return LaunchDescription(arguments + [simulation, odom_corrector, map_to_odom, tour_nodes])
