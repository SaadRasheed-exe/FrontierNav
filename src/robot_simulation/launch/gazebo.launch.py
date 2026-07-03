import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_sim = get_package_share_directory("robot_simulation")
    models_path = os.path.join(pkg_sim, "models")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": "-r " + os.path.join(
                pkg_sim,
                "worlds",
                "simple_world.sdf"
            )
        }.items()
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.pathsep.join([
            str(models_path),
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ])
    )

    return LaunchDescription([
        set_gz_resource_path,
        gazebo,
    ])