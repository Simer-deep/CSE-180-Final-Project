from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="search",
            executable="search_node",
            name="search_node",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "max_waypoints": 0,
                "dry_run": False,
                "spin_at_waypoints": True,
                "navigation_timeout": 120,
                "spin_timeout": 45
            }]
        )
    ])
