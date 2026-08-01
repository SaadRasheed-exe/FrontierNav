from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    frontier_detector = Node(
        package='robot_behaviours',
        executable='frontier_detector'
    )

    path_generator = Node(
        package='robot_behaviours',
        executable='path_generator'
    )

    path_follower = Node(
        package='robot_behaviours',
        executable='path_follower'
    )

    return LaunchDescription([
        frontier_detector,
        path_generator,
        path_follower
    ])