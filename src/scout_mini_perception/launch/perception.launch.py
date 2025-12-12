import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    perception_share = get_package_share_directory('scout_mini_perception')
    params_file = os.path.join(perception_share, 'config', 'perception_params.yaml')

    launch_camera = LaunchConfiguration('launch_camera')

    realsense_share = get_package_share_directory('realsense2_camera')
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(realsense_share, 'launch', 'rs_launch.py')),
        launch_arguments={
            'align_depth.enable': 'true',
            'enable_color': 'true',
            'enable_depth': 'true',
        }.items(),
        condition=IfCondition(launch_camera),
    )

    detector = Node(
        package='scout_object_detector',
        executable='detection_node',
        name='object_detection_node',
        output='screen',
        parameters=[params_file],
    )

    human_stop = Node(
        package='scout_mini_perception',
        executable='human_stop',
        name='human_stop',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_camera', default_value='true',
                              description='Start the RealSense driver with aligned depth'),
        realsense,
        detector,
        human_stop,
    ])
