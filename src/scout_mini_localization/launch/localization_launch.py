import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    loc_share = get_package_share_directory('scout_mini_localization')
    nav_share = get_package_share_directory('scout_mini_navigation')

    # map_server, amcl and the LiDAR chain all read their parameters from the
    # shared Nav2 parameter file; only the map path is overridden here.
    nav2_params_file = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    default_map = os.path.join(loc_share, 'maps', '4th_floor.yaml')
    rviz_config_file = os.path.join(loc_share, 'rviz', 'localization.rviz')

    use_rviz = LaunchConfiguration('use_rviz')
    map_file = LaunchConfiguration('map')

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[nav2_params_file, {'yaml_filename': map_file}],
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[nav2_params_file],
    )

    # The RoboSense driver publishes in frame "rslidar"; the URDF defines "laser_link".
    # Both frames sit at the same pose, so the transform is identity.
    rslidar_frame = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='rslidar_to_laser_link',
        arguments=['0', '0', '0', '0', '0', '0', 'laser_link', 'rslidar'],
        output='screen',
    )

    # The RoboSense RSHELIOS driver publishes on /rslidar_points.
    lidar_driver = Node(
        package='rslidar_sdk',
        executable='rslidar_sdk_node',
        name='rslidar_sdk',
        output='screen',
    )

    pointcloud_to_scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[nav2_params_file],
        remappings=[
            ('cloud_in', '/rslidar_points'),
            ('scan', '/scan'),
        ],
    )

    rviz = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2_localization',
        output='screen',
        arguments=['-d', rviz_config_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use simulation clock'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start RViz with the localization layout'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Absolute path to the map YAML file'),
        map_server,
        amcl,
        rslidar_frame,
        lidar_driver,
        pointcloud_to_scan,
        rviz,
    ])
