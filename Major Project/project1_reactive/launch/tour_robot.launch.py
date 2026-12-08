"""
Launch an adaptive tour on the PHYSICAL TurtleBot 4 (major project, plan Section 10).

Starts robot.launch.py (our reactive controller with robot_params.yaml) plus
the tour manager, using the measured lab course in config/building_lab.yaml.

Before starting: stand the robot on the taped start mark facing the start
heading. The tour starts by hand (auto_start is off for the robot):

  ros2 launch project1_reactive tour_robot.launch.py policy:=adaptive namespace:=/<ns>
  ros2 topic pub --once /<ns>/tour/start std_msgs/msg/Empty

Optional: disruptions_file:=<json> prints a cue when the blockage is due, so a
person can place the box across that hall at the right moment.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build the launch description."""
    pkg = get_package_share_directory('project1_reactive')
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    arguments = [
        DeclareLaunchArgument('namespace', default_value='', description='Robot namespace'),
        DeclareLaunchArgument('policy', default_value='adaptive',
                              choices=['adaptive', 'fixed', 'naive']),
        DeclareLaunchArgument('budget_min', default_value='18.0',
                              description='Tour length in tour minutes'),
        DeclareLaunchArgument('building_file',
                              default_value=os.path.join(pkg, 'config', 'building_lab.yaml')),
        DeclareLaunchArgument('tour_params',
                              default_value=os.path.join(pkg, 'config',
                                                         'tour_params_robot.yaml')),
        DeclareLaunchArgument('disruptions_file', default_value=''),
        DeclareLaunchArgument('seed', default_value='0'),
    ]

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'robot.launch.py')),
        launch_arguments=[('namespace', LaunchConfiguration('namespace'))])

    tour_manager = Node(
        package='project1_reactive', executable='tour_manager', name='tour_manager',
        namespace=LaunchConfiguration('namespace'), output='screen',
        parameters=[LaunchConfiguration('tour_params'), {
            'building_file': LaunchConfiguration('building_file'),
            'policy': LaunchConfiguration('policy'),
            'budget_min': LaunchConfiguration('budget_min'),
            'disruptions_file': LaunchConfiguration('disruptions_file'),
            'seed': LaunchConfiguration('seed'),
            'use_sim_time': False,
        }],
        remappings=tf_remaps)

    return LaunchDescription(arguments + [robot, tour_manager])
