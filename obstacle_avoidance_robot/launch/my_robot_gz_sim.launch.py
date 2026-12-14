import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_name = 'my_robot'
    pkg_share = get_package_share_directory(pkg_name)

    xacro_file = os.path.join(pkg_share, 'urdf', 'myrobot_gz.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    default_world = os.path.join(pkg_share, 'worlds', 'car_world_gz.sdf')

    world = LaunchConfiguration('world')
    camera_view = LaunchConfiguration('camera_view')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Path to Gazebo Sim world file'
    )
    declare_camera_view = DeclareLaunchArgument(
        'camera_view',
        default_value='true',
        description='Open an image window showing the front camera feed'
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )

    # Make sure Gazebo can resolve package://my_robot/...
    set_gz_resource = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg_share, '..') + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    )
    set_ign_resource = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=os.path.join(pkg_share, '..') + ':' + os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', world]}.items()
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

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'my_robot',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.15'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    camera_view_node = Node(
        package='image_view',
        executable='image_view',
        name='camera_view',
        output='screen',
        remappings=[('image', '/camera/image_raw')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(camera_view)
    )

    return LaunchDescription([
        declare_world,
        declare_camera_view,
        declare_use_sim_time,
        set_gz_resource,
        set_ign_resource,
        gz_sim,
        node_robot_state_publisher,
        spawn_entity,
        bridge,
        camera_view_node,
    ])
