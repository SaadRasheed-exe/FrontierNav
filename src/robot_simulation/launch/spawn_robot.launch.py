import os

from launch import LaunchDescription
from launch.substitutions import Command
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_robot = get_package_share_directory("robot_description")
    xacro_file = os.path.join(
        pkg_robot,
        "urdf",
        "robot.urdf.xacro"
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen"
    )

    robot_description = ParameterValue(
        Command(["xacro" + " " + xacro_file]),
        value_type=str
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": True}
        ],
        output="screen"
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "simple_two_wheel_bot",
            "-z", "0.15"
        ],
        output="screen"
    )

    image_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=[
            "/camera/image_raw"
        ],
        output="screen"
    )

    lidar_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"],
        output="screen"
    )

    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "0", "0", "0",
            "0", "0", "0",
            "base_link",
            "simple_two_wheel_bot/base_link/lidar_sensor"
        ],
        output="screen"
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager-timeout", "30"
        ],
        output="screen"
    )

    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager-timeout", "30"
        ],
        output="screen"
    )

    # Only spawn joint_state_broadcaster once spawn_robot has exited
    # (i.e. Gazebo has finished creating the entity and the
    # gz_ros2_control plugin has had a chance to load).
    delayed_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    # Only spawn diff_drive_controller once joint_state_broadcaster
    # has finished spawning, to avoid both spawners hitting the
    # controller_manager services simultaneously.
    delayed_diff_drive_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_spawner],
        )
    )

    return LaunchDescription([
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        image_bridge,
        lidar_bridge,
        lidar_tf,
        delayed_joint_state_broadcaster_spawner,
        delayed_diff_drive_spawner,
    ])