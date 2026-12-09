from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    run_search = LaunchConfiguration('run_search')
    model = LaunchConfiguration('model')
    confidence = LaunchConfiguration('confidence')

    return LaunchDescription([
        DeclareLaunchArgument('run_search', default_value='false'),
        DeclareLaunchArgument('model', default_value='yolov8n.pt'),
        DeclareLaunchArgument('confidence', default_value='0.5'),

        Node(
            package='detector',
            executable='rgb_detector',
            name='rgb_detector',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'image_topic': '/rgbd_camera/image',
                'detections_topic': '/person_detections',
                'model': model,
                'confidence': confidence,
                'max_rate': 2.0,
                'show_image': True
            }]
        ),

        Node(
            package='search',
            executable='depth_tracker',
            name='depth_tracker',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'depth_topic': '/rgbd_camera/depth_image',
                'camera_info_topic': '/rgbd_camera/camera_info',
                'detections_topic': '/person_detections',
                'min_depth': 0.4,
                'max_depth': 8.0,
                'merge_distance': 0.9
            }]
        ),

        Node(
            package='search',
            executable='warehouse_route',
            name='warehouse_route',
            output='screen',
            condition=IfCondition(run_search),
            parameters=[{
                'use_sim_time': True,
                'max_waypoints': 0,
                'spin_at_waypoints': True,
                'navigation_timeout': 600,
                'spin_timeout': 45
            }]
        )
    ])
