"""Phase 2: Gazebo Harmonic + custom Ackermann vehicle + bridge + vehicle interface
+ wheel/IMU odometry + localization (ground truth + noise) + RViz2.

TF tree:  map -> odom -> base_link -> {chassis, wheels, sensors}
          map -> odom_gt (identity; ground-truth odometry frame = world, for display only)
"""

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    visual = LaunchConfiguration('visual')
    sim_share = FindPackageShare('av_simulation')

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('av_description'), 'urdf', 'av_vehicle.urdf.xacro'])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' visual:=', visual]), value_type=str)
    vehicle_params = PathJoinSubstitution(
        [FindPackageShare('av_core'), 'config', 'vehicle_params.yaml'])
    se_params = PathJoinSubstitution(
        [FindPackageShare('av_state_estimation'), 'config', 'state_estimation.yaml'])
    sim_time = {'use_sim_time': True}

    # Lets Gazebo resolve package://av_description/... mesh URIs in the URDF.
    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([FindPackagePrefix('av_description'), 'share']))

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
        parameters=[{'robot_description': robot_description}, sim_time],
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': PathJoinSubstitution([sim_share, 'config', 'bridge.yaml'])},
                    sim_time],
    )

    vehicle_interface = Node(
        package='av_vehicle_interface', executable='vehicle_interface_node', output='screen',
        parameters=[vehicle_params, sim_time, {'rate_hz': 500.0}],
    )

    wheel_odometry = Node(
        package='av_state_estimation', executable='wheel_odometry_node', output='screen',
        parameters=[vehicle_params, se_params, sim_time],
    )

    localization = Node(
        package='av_state_estimation', executable='localization_noise_node', output='screen',
        parameters=[se_params, sim_time],
    )

    gt_frame = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['--frame-id', 'map', '--child-frame-id', 'odom_gt'],
        parameters=[sim_time],
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', PathJoinSubstitution([sim_share, 'rviz', 'vehicle.rviz'])],
        parameters=[sim_time],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty_test.sdf',
                              description='World file in av_simulation/worlds'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('visual', default_value='mesh',
                              description="Vehicle visual: 'mesh' or 'primitive'"),
        gz_resource_path,
        gazebo, spawn, robot_state_publisher, bridge, vehicle_interface,
        wheel_odometry, localization, gt_frame, rviz_node,
    ])
