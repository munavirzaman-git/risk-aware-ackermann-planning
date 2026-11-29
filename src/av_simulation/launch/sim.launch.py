"""Gazebo Harmonic + custom Ackermann vehicle + bridge + vehicle interface
+ wheel/IMU odometry + localization (ground truth + noise) + RViz2
+ (with scenario:=file.yaml) scenario world, vehicle spawned at the scenario start, global planner.

  ros2 launch av_simulation sim.launch.py                       # empty test world
  ros2 launch av_simulation sim.launch.py scenario:=<file.yaml>  # scenario world + planner

The scenario file (ROS parameter format, see hybrid_astar_benchmark --export) is the single source
for the Gazebo obstacles AND the planner's map, so the two cannot disagree.

TF tree:  map -> odom -> base_link -> {chassis, wheels, sensors}
          map -> odom_gt (identity; ground-truth odometry frame = world, for display only)
"""

import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def load_scenario(path):
    with open(path) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']['scenario']


def write_scenario_world(scenario, base_world, out_path):
    """Base world (physics, plugins, light, ground) + one static box model per obstacle."""
    with open(base_world) as f:
        sdf = f.read()
    ob = scenario['obstacles']
    models = []
    for i, (x, y, yaw, length, width, height) in enumerate(zip(
            ob['x'], ob['y'], ob['yaw'], ob['length'], ob['width'], ob['height'])):
        size = f'{length} {width} {height}'
        models.append(f"""
    <model name="obstacle_{i}">
      <static>true</static>
      <pose>{x} {y} {0.5 * height} 0 0 {yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.55 0.55 0.6 1</ambient><diffuse>0.55 0.55 0.6 1</diffuse></material>
        </visual>
      </link>
    </model>""")
    sdf = sdf.replace('</world>', ''.join(models) + '\n  </world>')
    with open(out_path, 'w') as f:
        f.write(sdf)
    return out_path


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

    def scenario_setup(context):
        """Gazebo world, spawn pose and planner depend on the scenario file (if any)."""
        scenario_file = LaunchConfiguration('scenario').perform(context)
        share = get_package_share_directory('av_simulation')
        base_world = os.path.join(share, 'worlds', LaunchConfiguration('world').perform(context))
        start = (0.0, 0.0, 0.0)
        actions = []
        if scenario_file:
            scenario_file = os.path.abspath(os.path.expanduser(scenario_file))
            sc = load_scenario(scenario_file)
            world_path = write_scenario_world(
                sc, os.path.join(share, 'worlds', 'empty_test.sdf'),
                os.path.join(tempfile.gettempdir(), f"av_scenario_{sc['name']}.sdf"))
            start = tuple(float(v) for v in sc['start'])
            actions.append(Node(
                package='av_global_planning', executable='global_planner_node', output='screen',
                parameters=[vehicle_params, scenario_file, sim_time]))
        else:
            world_path = base_world
        actions.insert(0, IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': f'-r {world_path}', 'on_exit_shutdown': 'true'}.items(),
        ))
        actions.insert(1, Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-topic', 'robot_description', '-name', 'av',
                       '-x', str(start[0]), '-y', str(start[1]), '-z', '0.02',
                       '-Y', str(start[2])],
        ))
        return actions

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
        DeclareLaunchArgument('scenario', default_value='',
                              description='Scenario file (ROS parameter YAML); empty = test world'),
        gz_resource_path,
        OpaqueFunction(function=scenario_setup),
        robot_state_publisher, bridge, vehicle_interface,
        wheel_odometry, localization, gt_frame, rviz_node,
    ])
