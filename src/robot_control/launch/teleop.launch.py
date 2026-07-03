from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():

    twist_stamper = Node(
        package="twist_stamper",
        executable="twist_stamper",
        remappings=[
            ("cmd_vel_in", "cmd_vel"),
            ("cmd_vel_out", "diff_drive_controller/cmd_vel"),
        ],
        output="screen"
    )

    teleop = ExecuteProcess(
        cmd=[
            "xterm", "-e",
            "ros2", "run", "teleop_twist_keyboard", "teleop_twist_keyboard"
        ],
        output="screen"
    )

    return LaunchDescription([
        twist_stamper,
        teleop,
    ])