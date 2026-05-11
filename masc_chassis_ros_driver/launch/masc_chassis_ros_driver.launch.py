"""MASC chassis ROS2 driver launch file."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('masc_chassis_ros_driver')

    driver_params = DeclareLaunchArgument(
        'driver_params',
        default_value=os.path.join(pkg_dir, 'config', 'ros2', 'driver_params.yaml'),
        description='MASC chassis driver parameter file',
    )

    driver_node = Node(
        package='masc_chassis_ros_driver',
        executable='masc_chassis_ros_driver_node',
        name='masc_chassis',
        output='screen',
        parameters=[LaunchConfiguration('driver_params')],
        remappings=[
            ('~/cmd_vel', 'cmd_vel'),
        ],
    )

    return LaunchDescription([
        driver_params,
        driver_node,
    ])
