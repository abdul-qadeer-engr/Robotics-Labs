import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    headless = LaunchConfiguration("headless")

    declare_headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo server-only (no GUI)",
    )

    pkg_desc = get_package_share_directory("rrp_scara_description")
    pkg_moveit = get_package_share_directory("rrp_scara_moveit_config")

    world = os.path.join(pkg_desc, "worlds", "pick_place.sdf")
    xacro_file = os.path.join(pkg_moveit, "config", "rrp_scara.urdf.xacro")
    controllers_yaml = os.path.join(pkg_moveit, "config", "ros2_controllers.yaml")

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " ros2_control_hardware_type:=gz_ros2_control/GazeboSimSystem"]),
        value_type=str,
    )

    from launch.conditions import IfCondition, UnlessCondition

    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world}"}.items(),
        condition=UnlessCondition(headless),
    )
    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r -s {world}"}.items(),
        condition=IfCondition(headless),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-name", "rrp_scara", "-topic", "robot_description", "-x", "0", "-y", "0", "-z", "0"],
        output="screen",
    )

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

    # Bridge clock (useful for ros2 time)
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    return LaunchDescription(
        [
            declare_headless,
            gz_sim_gui,
            gz_sim_headless,
            clock_bridge,
            robot_state_publisher,
            TimerAction(period=4.0, actions=[spawn_robot]),
            TimerAction(period=8.0, actions=[spawn_jsb, spawn_arm, spawn_gripper]),
        ]
    )
