import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Nav2 publishes on "cmd_vel" by default. Remap to "navigation/cmd_vel" so
# twist_mux (scout_mini_base) can arbitrate against the human stop and teleop.
CMD_VEL_REMAP = [('cmd_vel', 'navigation/cmd_vel')]


def _nav_node(executable, package, params_file, remappings=None):
    return Node(
        package=package,
        executable=executable,
        name=executable,
        output='screen',
        parameters=[params_file],
        remappings=remappings or [],
    )


def generate_launch_description():
    nav_share = get_package_share_directory('scout_mini_navigation')
    localization_share = get_package_share_directory('scout_mini_localization')
    params = os.path.join(nav_share, 'config', 'nav2_params.yaml')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(localization_share, 'launch', 'localization_launch.py')),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'), 'use_rviz': 'false'}.items(),
    )

    servers = [
        _nav_node('planner_server', 'nav2_planner', params),
        _nav_node('smoother_server', 'nav2_smoother', params),
        _nav_node('controller_server', 'nav2_controller', params, CMD_VEL_REMAP),
        _nav_node('behavior_server', 'nav2_behaviors', params, CMD_VEL_REMAP),
        _nav_node('bt_navigator', 'nav2_bt_navigator', params),
        _nav_node('waypoint_follower', 'nav2_waypoint_follower', params),
    ]

    rviz = Node(
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        package='rviz2',
        executable='rviz2',
        name='rviz2_navigation',
        output='screen',
        arguments=['-d', os.path.join(nav_share, 'rviz', 'navigation.rviz')],
    )

    # Lifecycle managers start after the servers have had time to come up.
    # Localization goes first, because navigation needs the map→odom transform.
    managers = [
        TimerAction(period=15.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen', parameters=[params])]),
        TimerAction(period=30.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen', parameters=[params])]),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use simulation clock'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Start RViz (navigation layout)'),
        localization,
        *servers,
        rviz,
        *managers,
    ])
