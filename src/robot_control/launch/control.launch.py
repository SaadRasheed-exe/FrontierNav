from launch_ros.actions import Node
from launch import LaunchDescription


def generate_launch_description():

    target_follower = Node(
        package='robot_control',
        executable='target_follower'
    )

    return LaunchDescription([
        target_follower
    ])