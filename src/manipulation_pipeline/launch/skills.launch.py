from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # MoveIt (demo.launch.py) is started separately, see the README.
    use_vision = LaunchConfiguration('use_vision')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_vision', default_value='false',
            description='Find the object with the RGB-D camera instead of the simulated TF frame'),

        Node(package='manipulation_skills', executable='move_to_pose_server', output='screen'),
        Node(package='manipulation_pipeline', executable='pick_place_skills', output='screen'),

        Node(package='manipulation_pipeline', executable='scene_broadcaster', output='screen',
             condition=UnlessCondition(use_vision)),
        Node(package='manipulation_pipeline', executable='scene_broadcaster', output='screen',
             parameters=[{'publish_object': False}], condition=IfCondition(use_vision)),
        Node(package='manipulation_pipeline', executable='synthetic_camera', output='screen',
             condition=IfCondition(use_vision)),
        Node(package='manipulation_pipeline', executable='object_detector', output='screen',
             condition=IfCondition(use_vision)),
    ])
