"""
MoveIt 2 + ros2_control simulation of the Panda for this pipeline.

Same stack as moveit_resources_panda_moveit_config's demo.launch.py (mock
hardware, OMPL/CHOMP/Pilz pipelines, arm + hand controllers), but RViz is
optional so the stack also runs headless in tests and CI:

    ros2 launch manipulation_pipeline sim.launch.py              # with RViz
    ros2 launch manipulation_pipeline sim.launch.py rviz:=false  # headless
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config_pkg = get_package_share_directory('moveit_resources_panda_moveit_config')

    moveit_config = (
        MoveItConfigsBuilder('moveit_resources_panda')
        .robot_description(
            file_path='config/panda.urdf.xacro',
            mappings={'ros2_control_hardware_type': 'mock_components'},
        )
        .robot_description_semantic(file_path='config/panda.srdf')
        .trajectory_execution(file_path='config/gripper_moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl', 'chomp', 'pilz_industrial_motion_planner'])
        .to_moveit_configs()
    )

    def spawner(controller):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[controller, '--controller-manager', '/controller_manager'],
        )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            parameters=[moveit_config.to_dict()],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='log',
            arguments=['-d', os.path.join(config_pkg, 'launch', 'moveit.rviz')],
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.planning_pipelines,
                moveit_config.robot_description_kinematics,
            ],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            output='log',
            arguments=['--frame-id', 'world', '--child-frame-id', 'panda_link0'],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='both',
            parameters=[moveit_config.robot_description],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[os.path.join(config_pkg, 'config', 'ros2_controllers.yaml')],
            remappings=[('/controller_manager/robot_description', '/robot_description')],
            output='screen',
        ),
        spawner('joint_state_broadcaster'),
        spawner('panda_arm_controller'),
        spawner('panda_hand_controller'),
    ])
