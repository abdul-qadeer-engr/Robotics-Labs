import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_name = 'my_robot'
    pkg_share = get_package_share_directory(pkg_name)

    xacro_file = os.path.join(pkg_share, 'urdf', 'myrobot.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    default_world = os.path.join(pkg_share, 'worlds', 'car_world.world')
    default_rviz = os.path.join(pkg_share, 'config', 'my_robot.rviz')

    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    camera_view = LaunchConfiguration('camera_view')
    avoider = LaunchConfiguration('avoider')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Full path to world file to load'
    )

    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Whether to start RViz2'
    )

    declare_camera_view = DeclareLaunchArgument(
        'camera_view',
        default_value='true',
        description='Whether to open an image window showing the front camera feed'
    )

    declare_avoider = DeclareLaunchArgument(
        'avoider',
        default_value='true',
        description='Whether to start the obstacle avoidance node'
    )

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock'
    )

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': use_sim_time
        }]
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'my_robot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.15'
        ],
        output='screen'
    )

    spawn_entity_delayed = TimerAction(period=8.0, actions=[spawn_entity])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', default_rviz],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz)
    )

    camera_view_node = Node(
        package='image_view',
        executable='image_view',
        name='camera_view',
        output='screen',
        remappings=[('image', '/my_robot/camera1/image_raw')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(camera_view)
    )

    avoider_node = Node(
        package='my_robot',
        executable='diff_drive',
        name='obstacle_avoider',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(avoider)
    )

    return LaunchDescription([
        declare_world,
        declare_rviz,
        declare_camera_view,
        declare_avoider,
        declare_use_sim_time,
        gazebo,
        node_robot_state_publisher,
        spawn_entity_delayed,
        rviz_node,
        camera_view_node,
        avoider_node,
    ])
