from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    run_search = LaunchConfiguration('run_search')
    model = LaunchConfiguration('model')
    confidence = LaunchConfiguration('confidence')
    max_rate = LaunchConfiguration('max_rate')
    confirmation_observations = LaunchConfiguration('confirmation_observations')
    scan_steps = LaunchConfiguration('scan_steps')
    scan_pause = LaunchConfiguration('scan_pause')
    max_waypoints = LaunchConfiguration('max_waypoints')

    search_node = Node(
        package='search',
        executable='warehouse_route',
        output='screen',
        condition=IfCondition(run_search),
        parameters=[{
            'use_sim_time': True,
            'max_waypoints': ParameterValue(max_waypoints, value_type=int),
            'spin_at_waypoints': True,
            'scan_steps': ParameterValue(scan_steps, value_type=int),
            'scan_pause': ParameterValue(scan_pause, value_type=float),
            'navigation_timeout': 600,
            'spin_timeout': 45,
            'integrated_tracking': True,
            'merge_distance': 0.6,
            'confirmation_observations': ParameterValue(confirmation_observations, value_type=int)
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument('run_search', default_value='false'),
        DeclareLaunchArgument('model', default_value='yolov8n.pt'),
        DeclareLaunchArgument('confidence', default_value='0.5'),
        DeclareLaunchArgument('max_rate', default_value='4.0'),
        DeclareLaunchArgument('confirmation_observations', default_value='5'),
        DeclareLaunchArgument('scan_steps', default_value='2'),
        DeclareLaunchArgument('scan_pause', default_value='0.0'),
        DeclareLaunchArgument('max_waypoints', default_value='0'),
        RegisterEventHandler(
            OnProcessExit(
                target_action=search_node,
                on_exit=[EmitEvent(event=Shutdown(reason='Warehouse search exited'))]
            )
        ),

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
                'confidence': ParameterValue(confidence, value_type=float),
                'max_rate': ParameterValue(max_rate, value_type=float),
                'show_image': True
            }]
        ),

        Node(
            package='search',
            executable='depth_tracker',
            output='screen',
            condition=UnlessCondition(run_search),
            parameters=[{
                'use_sim_time': True,
                'depth_topic': '/rgbd_camera/depth_image',
                'camera_info_topic': '/rgbd_camera/camera_info',
                'detections_topic': '/person_detections',
                'min_depth': 0.4,
                'max_depth': 8.0,
                'merge_distance': 0.6,
                'confirmation_observations': ParameterValue(confirmation_observations, value_type=int)
            }]
        ),

        search_node

    ])
