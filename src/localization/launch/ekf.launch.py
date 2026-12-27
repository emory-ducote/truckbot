import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ekf_config = os.path.join(get_package_share_directory("localization"), "config", "ekf.yaml")
    return LaunchDescription(
        [
            Node(
                package="localization",
                executable="ekf",
                name="ekf",
                output="screen",
                parameters=[ekf_config],
            ),
        ]
    )
