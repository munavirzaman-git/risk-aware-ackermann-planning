"""Phase 2 M1: Gazebo Harmonic + custom Ackermann vehicle + bridge + vehicle interface."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('world')
    sim_share = FindPackageShare('av_simulation')

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('av_description'), 'urdf', 'av_vehicle.urdf.xacro'])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    vehicle_params = PathJoinSubstitution(
        [FindPackageShare('av_core'), 'config', 'vehicle_params.yaml'])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={
            'gz_args': ['-r ', PathJoinSubstitution([sim_share, 'worlds', world])],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'av', '-z', '0.02'],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{
            'config_file': PathJoinSubstitution([sim_share, 'config', 'bridge.yaml']),
            'use_sim_time': True,
        }],
    )

    vehicle_interface = Node(
        package='av_vehicle_interface', executable='vehicle_interface_node', output='screen',
        parameters=[vehicle_params, {'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty_test.sdf',
                              description='World file in av_simulation/worlds'),
        gazebo, spawn, robot_state_publisher, bridge, vehicle_interface,
    ])
