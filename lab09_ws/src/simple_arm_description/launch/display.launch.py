from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Find the installed package
    package_folder = Path(
        get_package_share_directory('simple_arm_description')
    )

    robot_file = package_folder / 'urdf' / 'simple_arm.urdf'
    robot_description = robot_file.read_text(encoding='utf-8')

    return LaunchDescription([
        # Publishes robot link coordinate transforms
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen'
        ),

        # Provides sliders for movable joints
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen'
        ),

        # Opens RViz
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen'
        ),
    ])
