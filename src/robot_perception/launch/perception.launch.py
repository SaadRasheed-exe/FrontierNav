from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    target_finder = Node(
        package='robot_perception',
        executable='target_finder'
    )

    viewer = Node(
        package='robot_perception',
        executable='view'
    )

    return LaunchDescription([
        target_finder,
        viewer
    ])