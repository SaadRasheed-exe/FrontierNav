from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    frontier_detector = Node(
        package='robot_behaviours',
        executable='frontier_detector'
    )

    frontier_planner = Node(
        package='robot_behaviours',
        executable='frontier_planner'
    )

    return LaunchDescription([
        frontier_detector,
        frontier_planner
    ])