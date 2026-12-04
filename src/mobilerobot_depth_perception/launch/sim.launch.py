import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('mobilerobot_depth_perception')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    default_xacro_path = os.path.join(
        pkg_share, 'description', 'turtlebot4_standard.urdf.xacro'
    )
    default_world_path = os.path.join(pkg_share, 'worlds', 'lab_room.sdf')
    default_rviz_path = os.path.join(pkg_share, 'rviz', 'perception_setup.rviz')
    bridge_config_path = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')
    models_path = os.path.join(pkg_share, 'models')
    worlds_path = os.path.join(pkg_share, 'worlds')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    robot_description = ParameterValue(
        Command([
            'xacro ',
            LaunchConfiguration('model'),
            ' oakd_pitch:=',
            LaunchConfiguration('oakd_pitch'),
        ]),
        value_type=str,
    )

    set_gz_models_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=models_path,
    )
    set_gz_worlds_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=worlds_path,
    )

    # Start Gazebo Jetty running the custom Lab Room arena
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # Publish URDF robot_description and static/dynamic link TF transforms
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': use_sim_time},
        ],
    )

    # Spawn TurtleBot 4 Standard in the West lab corridor facing East
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_turtlebot4',
        output='screen',
        arguments=[
            '-name', 'turtlebot4',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
        ],
    )

    # Bridge Gazebo Jetty topics <-> ROS 2 Lyrical topics
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        parameters=[
            {'config_file': bridge_config_path},
            {'use_sim_time': use_sim_time},
        ],
    )

    # Launch RViz2 with TA 1 perception preset
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value=default_xacro_path,
            description='Absolute path to TurtleBot 4 Standard Xacro file',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=default_world_path,
            description='Absolute path to Gazebo Jetty Lab Room SDF file',
        ),
        DeclareLaunchArgument(
            'rvizconfig',
            default_value=default_rviz_path,
            description='Absolute path to RViz2 configuration file',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock from /clock',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 perception preset alongside Gazebo',
        ),
        DeclareLaunchArgument(
            'x',
            default_value='1.0',
            description='Robot spawn X coordinate in meters',
        ),
        DeclareLaunchArgument(
            'y',
            default_value='7.0',
            description='Robot spawn Y coordinate in meters',
        ),
        DeclareLaunchArgument(
            'z',
            default_value='0.02',
            description='Robot spawn Z coordinate in meters',
        ),
        DeclareLaunchArgument(
            'yaw',
            default_value='0.0',
            description='Robot spawn yaw angle in radians (0.0 = facing East)',
        ),
        DeclareLaunchArgument(
            'oakd_pitch',
            default_value='0.0',
            description='OAK-D camera pitch angle in radians',
        ),
        set_gz_models_path,
        set_gz_worlds_path,
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
        rviz2,
    ])
