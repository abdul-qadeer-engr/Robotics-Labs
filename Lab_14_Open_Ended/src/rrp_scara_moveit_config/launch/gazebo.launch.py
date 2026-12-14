import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    ros2_control_hardware_type = LaunchConfiguration("ros2_control_hardware_type")
    headless = LaunchConfiguration("headless")

    declare_hw = DeclareLaunchArgument(
        "ros2_control_hardware_type",
        default_value="gz_ros2_control/GazeboSimSystem",
        description="ros2_control hardware plugin to use",
    )
    declare_headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo headless (server-only, no GUI)",
    )

    moveit_config = (
        MoveItConfigsBuilder("rrp_scara", package_name="rrp_scara_moveit_config")
        .robot_description(
            mappings={"ros2_control_hardware_type": ros2_control_hardware_type}
        )
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    # Gazebo (Ignition/Fortress via ros_gz_sim)
    # gz_version 6 = Ignition Fortress (matches Humble's gz_ros2_control build)
    # Use headless:=true if GUI/OpenGL is unavailable.
    from launch.conditions import IfCondition, UnlessCondition
    from launch.substitutions import PythonExpression

    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r empty.sdf", "gz_version": "6"}.items(),
        condition=UnlessCondition(headless),
    )
    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r -s empty.sdf", "gz_version": "6"}.items(),
        condition=IfCondition(headless),
    )

    # Robot state publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[moveit_config.robot_description, {"use_sim_time": True}],
        output="screen",
    )

    # Spawn robot into Gazebo
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "rrp_scara",
            "-topic", "robot_description",
            "-x", "0", "-y", "0", "-z", "0",
        ],
        output="screen",
    )

    # Spawn controllers
    spawn_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )
    spawn_arm = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )
    spawn_gripper = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # Move group
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True},
        ],
    )

    # Delay spawners/moveit a bit so Gazebo + robot are up
    delayed_spawn = TimerAction(period=5.0, actions=[spawn_robot])
    delayed_controllers = TimerAction(period=8.0, actions=[spawn_jsb, spawn_arm, spawn_gripper])
    delayed_moveit = TimerAction(period=12.0, actions=[move_group])

    return LaunchDescription(
        [
            declare_hw,
            declare_headless,
            gz_sim_gui,
            gz_sim_headless,
            robot_state_publisher,
            delayed_spawn,
            delayed_controllers,
            delayed_moveit,
        ]
    )
