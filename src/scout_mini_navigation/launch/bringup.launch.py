"""Bring up the full autonomy stack on the Scout Mini.

Starts, in order:
  1. Base driver (ros2_control, diff drive, twist_mux, robot_state_publisher)
  2. Navigation (localization, Nav2 servers, lifecycle managers)
  3. Perception (YOLO detector and human stop)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(package, launch_file, arguments=None, condition=None):
    share = get_package_share_directory(package)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', launch_file)),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def generate_launch_description():
    use_rviz = LaunchConfiguration('use_rviz')
    enable_perception = LaunchConfiguration('enable_perception')

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start RViz (navigation layout)'),
        DeclareLaunchArgument('enable_perception', default_value='true',
                              description='Start YOLO detector and human stop node'),

        _include('scout_mini_base', 'base_launch.py'),
        _include('scout_mini_navigation', 'nav2.launch.py', {'use_rviz': use_rviz}),
        _include('scout_mini_perception', 'perception.launch.py',
                 condition=IfCondition(enable_perception)),
    ])
