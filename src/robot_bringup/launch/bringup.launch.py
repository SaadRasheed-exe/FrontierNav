import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("robot_simulation"),
                "launch",
                "gazebo.launch.py"
            )
        )
    )

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("robot_simulation"),
                "launch",
                "spawn_robot.launch.py"
            )
        )
    )

    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("robot_perception"),
                "launch",
                "perception.launch.py"
            )
        )
    )

    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("robot_control"),
                "launch",
                "control.launch.py"
            )
        )
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("robot_slam"),
                "launch",
                "slam.launch.py"
            )
        )
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("robot_description"),
                "launch",
                "display.launch.py"
            )
        )
    )

    rviz_after_slam = RegisterEventHandler(
        OnProcessStart(
            target_action=slam,
            on_start=[rviz]
        )
    )

    return LaunchDescription([
        gazebo,
        spawn_robot,
        perception,
        controller,
        slam,
        rviz_after_slam 
    ])