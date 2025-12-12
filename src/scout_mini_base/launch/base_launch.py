import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _spawner(controller):
    return Node(
        package='controller_manager',
        executable='spawner',
        arguments=[controller, '--controller-manager', '/controller_manager'],
        output='screen',
    )


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory('scout_mini_base'), 'config', 'scout_mini.yaml')
    robot_config = LaunchConfiguration('robot_config_dir')

    robot_description = {
        'robot_description': Command([
            PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
            PathJoinSubstitution([FindPackageShare('scout_mini_description'), 'urdf', 'scout_mini.urdf.xacro']),
        ]),
    }

    return LaunchDescription([
        DeclareLaunchArgument('robot_config_dir', default_value=default_config,
                              description='Path to the ros2_control and twist_mux parameter file'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[robot_description, robot_config],
            output='screen',
        ),
        _spawner('joint_state_broadcaster'),
        _spawner('scout_mini_base_controller'),
        Node(
            package='twist_mux',
            executable='twist_mux',
            output='screen',
            parameters=[robot_config],
            # Single output: the diff drive controller consumes unstamped velocity.
            remappings=[('/cmd_vel_out', '/scout_mini_base_controller/cmd_vel_unstamped')],
        ),
    ])
