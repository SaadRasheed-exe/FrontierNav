from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'map_frame': 'map',
            'scan_topic': '/scan',
            'max_laser_range': 15.0,
            'map_update_interval': 2.0,
        }],
        # IMPORTANT: lifecycle node, but no manual transitions
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['slam_toolbox'],
            'bond_timeout': 10.0,
        }]
    )

    return LaunchDescription([
        slam_toolbox,
        lifecycle_manager
    ])