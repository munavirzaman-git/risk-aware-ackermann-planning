"""Gazebo Harmonic + custom Ackermann vehicle + bridge + vehicle interface
+ wheel/IMU odometry + localization (ground truth + noise) + RViz2
+ (with scenario:=file.yaml) scenario world, vehicle spawned at the scenario start, global planner.

  ros2 launch av_simulation sim.launch.py                       # empty test world
  ros2 launch av_simulation sim.launch.py scenario:=<file.yaml>  # scenario world + global planner
  ros2 launch av_simulation sim.launch.py road_scenario:=<file.yaml>  # road world + local planner
                                                                       # + Pure Pursuit (car drives)

The scenario file (ROS parameter format, see hybrid_astar_benchmark --export) is the single source
for the Gazebo obstacles AND the planner's map, so the two cannot disagree.

TF tree:  map -> odom -> base_link -> {chassis, wheels, sensors}
          map -> odom_gt (identity; ground-truth odometry frame = world, for display only)
"""

import math
import os
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import photo  # noqa: E402  (Phase 10 media: optional photo materials and sky)
import scenery  # noqa: E402  (Phase 10 media: optional, visual-only scenery)


def load_scenario(path):
    with open(path) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']['scenario']


def overview_camera(scenario, media_dir, rate):
    """Static top-down camera over the whole scenario map (Phase 10 media); image right = +x."""
    # frame the obstacles, start and goal (+ margin), not the whole map: the car stays visible
    ob = scenario['obstacles']
    xs = list(ob['x']) + [scenario['start'][0], scenario['goal'][0]]
    ys = list(ob['y']) + [scenario['start'][1], scenario['goal'][1]]
    margin = 5.0
    w = max(xs) - min(xs) + 2 * margin
    h = max(ys) - min(ys) + 2 * margin
    cx, cy = 0.5 * (max(xs) + min(xs)), 0.5 * (max(ys) + min(ys))
    fov = 1.2
    vfov = 2.0 * math.atan(math.tan(0.5 * fov) * 9.0 / 16.0)
    z = 1.08 * max(0.5 * w / math.tan(0.5 * fov), 0.5 * h / math.tan(0.5 * vfov))
    return f"""
    <model name="media_overview">
      <static>true</static>
      <pose>{cx} {cy} {z} 0 1.5707963 1.5707963</pose>
      <link name="link">
        <sensor name="media_overview" type="camera">
          <always_on>1</always_on>
          <update_rate>{rate}</update_rate>
          <topic>/media/overview</topic>
          <camera>
            <horizontal_fov>{fov}</horizontal_fov>
            <image><width>960</width><height>540</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>400</far></clip>
            <save enabled="true"><path>{media_dir}/overview</path></save>
          </camera>
        </sensor>
      </link>
    </model>"""


def write_scenario_world(scenario, base_world, out_path, extra='', tex_dir=None, assets=None):
    """Base world (physics, plugins, light, ground) + one static box model per obstacle (+ extra SDF).
    tex_dir set (scenery:=true): car-shaped / textured obstacle visuals + lot scenery; collisions unchanged."""
    with open(base_world) as f:
        sdf = f.read()
    ob = scenario['obstacles']
    models = []
    for i, (x, y, yaw, length, width, height) in enumerate(zip(
            ob['x'], ob['y'], ob['yaw'], ob['length'], ob['width'], ob['height'])):
        size = f'{length} {width} {height}'
        visual = (scenery.obstacle_visuals(i, length, width, height, tex_dir) if tex_dir else
                  f"""<visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.55 0.55 0.6 1</ambient><diffuse>0.55 0.55 0.6 1</diffuse></material>
        </visual>""")
        models.append(f"""
    <model name="obstacle_{i}">
      <static>true</static>
      <pose>{x} {y} {0.5 * height} 0 0 {yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        {visual}
      </link>
    </model>""")
    if tex_dir:
        extra += scenery.lot_scenery(scenario, tex_dir, assets=assets)
        sdf = photo.apply_sky(sdf, assets)
    sdf = sdf.replace('</world>', ''.join(models) + extra + '\n  </world>')
    with open(out_path, 'w') as f:
        f.write(sdf)
    return out_path


def load_road(path):
    with open(path) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']['road']


def write_road_world(road, base_world, out_path, tex_dir=None, assets=None):
    """Base world + one static 'road' model (asphalt, edge lines, dashed lane lines; visual only)
    + one static box per obstacle. tex_dir set (scenery:=true): textured asphalt, car-shaped traffic and
    obstacle visuals, kerbs, pavement, trees, buildings, lamps; collisions and poses unchanged."""
    with open(base_world) as f:
        sdf = f.read()
    xs, ys = road['x'], road['y']
    lanes, lw = int(road['lanes']), float(road['lane_width'])
    d_right, d_left = -0.5 * lw, (lanes - 0.5) * lw
    d_mid = 0.5 * (d_right + d_left)
    width = d_left - d_right + 0.6

    def box(i, x, y, z, yaw, length, w, h, rgb, tex=None):
        mat = (scenery.textured(f'{tex_dir}/{tex}', rgb) if tex and tex_dir else
               f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>')
        return (f'<visual name="v{i}"><pose>{x} {y} {z} 0 0 {yaw}</pose>'
                f'<geometry><box><size>{length} {w} {h}</size></box></geometry>{mat}</visual>')

    visuals, n = [], 0
    step = max(1, int(round(4.0 / max(1e-6, math.hypot(xs[1] - xs[0], ys[1] - ys[0])))))
    s_acc = 0.0
    for i in range(0, len(xs) - 1, step):
        j = min(i + step, len(xs) - 1)
        x0, y0, x1, y1 = xs[i], ys[i], xs[j], ys[j]
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-6:
            continue
        th = math.atan2(y1 - y0, x1 - x0)
        nx, ny = -math.sin(th), math.cos(th)
        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        if not (assets is not None and assets.has('asphalt')):
            visuals.append(box(n, mx + nx * d_mid, my + ny * d_mid, 0.003, th, L + 0.15, width, 0.006,
                               '0.25 0.25 0.27' if not tex_dir else '0.95 0.95 0.95', 'asphalt.png')); n += 1
        for d in (d_right, d_left):
            visuals.append(box(n, mx + nx * d, my + ny * d, 0.008, th, L + 0.15, 0.15, 0.006,
                               '0.95 0.95 0.95')); n += 1
        for k in range(1, lanes):
            if int(s_acc // 6.0) % 2 == 0:   # dashed: 6 m pattern at the segment level
                d = d_right + k * lw
                visuals.append(box(n, mx + nx * d, my + ny * d, 0.008, th, L, 0.12, 0.006,
                                   '0.95 0.95 0.95')); n += 1
        s_acc += L
    if assets is not None and assets.has('asphalt'):   # photo asphalt: one tiled mesh instead of boxes
        path = photo.road_strip(f"{road.get('name', 'road')}_asphalt", xs, ys, d_right - 0.3, d_left + 0.3,
                                0.006, 6.0)
        visuals.append(photo.mesh_visual('asphalt', path, assets.material('asphalt'), cast_shadows=False))
    road_model = ('<model name="road"><static>true</static><link name="link">'
                  + ''.join(visuals) + '</link></model>')
    ob = road.get('obstacles', {})
    models = []
    for i, (x, y, yaw, length, w, h) in enumerate(zip(ob.get('x', []), ob.get('y', []),
                                                      ob.get('yaw', []), ob.get('length', []),
                                                      ob.get('width', []), ob.get('height', []))):
        size = f'{length} {w} {h}'
        visual = (scenery.obstacle_visuals(i, length, w, h, tex_dir) if tex_dir else
                  f"""<visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.8 0.3 0.2 1</ambient><diffuse>0.8 0.3 0.2 1</diffuse></material>
        </visual>""")
        models.append(f"""
    <model name="obstacle_{i}">
      <static>true</static>
      <pose>{x} {y} {0.5 * h} 0 0 {yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        {visual}
      </link>
    </model>""")
    tr = road.get('traffic', {})
    xs0, ys0 = road['x'], road['y']
    for i, (lane, s0, length, w) in enumerate(zip(tr.get('lane0', []), tr.get('s0', []),
                                                  tr.get('length', []), tr.get('width', []))):
        # initial pose only; traffic_node moves these every tick (static: physics never moves them)
        k = max(0, min(len(xs0) - 2, int(round(s0))))
        th = math.atan2(ys0[k + 1] - ys0[k], xs0[k + 1] - xs0[k])
        d = float(lane) * lw
        x, y = xs0[k] - math.sin(th) * d, ys0[k] + math.cos(th) * d
        size = f'{length} {w} 1.5'
        visual = (scenery.car_visuals(length, w, scenery.CAR_COLORS[i % len(scenery.CAR_COLORS)], -0.75)
                  if tex_dir else f"""<visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.2 0.45 0.9 1</ambient><diffuse>0.2 0.45 0.9 1</diffuse></material>
        </visual>""")
        models.append(f"""
    <model name="traffic_{i}">
      <static>true</static>
      <pose>{x} {y} 0.75 0 0 {th}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        {visual}
      </link>
    </model>""")
    if tex_dir:
        road_model += scenery.road_scenery(road, d_right, d_left, tex_dir, assets=assets)
        sdf = photo.apply_sky(sdf, assets)
    sdf = sdf.replace('</world>', road_model + ''.join(models) + '\n  </world>')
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
        Command(['xacro ', xacro_file, ' visual:=', visual,
                 ' media_cameras:=', LaunchConfiguration('media_cameras'),
                 ' media_dir:=', LaunchConfiguration('media_dir'),
                 ' media_rate:=', LaunchConfiguration('media_rate')]), value_type=str)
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
        road_file = LaunchConfiguration('road_scenario').perform(context)
        share = get_package_share_directory('av_simulation')
        base_world = os.path.join(share, 'worlds', LaunchConfiguration('world').perform(context))
        start = (0.0, 0.0, 0.0)
        actions = []
        tex_dir = (os.path.join(share, 'textures')
                   if LaunchConfiguration('scenery').perform(context) == 'true' else None)
        assets = photo.Assets(os.path.expanduser(LaunchConfiguration('media_assets').perform(context))
                              ) if tex_dir else None
        if scenario_file and road_file:
            raise RuntimeError('use either scenario:= (global planning) or road_scenario:= (local planning)')
        carla = LaunchConfiguration('simulator').perform(context) == 'carla'
        if carla and not road_file:
            raise RuntimeError('simulator:=carla needs road_scenario:= (a CARLA scenario from '
                               'tools/carla/make_carla_scenarios.py)')
        if road_file:
            road_file = os.path.abspath(os.path.expanduser(road_file))
            road = load_road(road_file)
            world_path = write_road_world(
                road, os.path.join(share, 'worlds', 'empty_test.sdf'),
                os.path.join(tempfile.gettempdir(), f"av_road_{road['name']}.sdf"), tex_dir, assets)
            start = tuple(float(v) for v in road['start'][:3])
            refine = LaunchConfiguration('refine').perform(context)
            policy = LaunchConfiguration('margin_policy').perform(context)
            planner_extra = {
                'planner.margin_policy': policy,
                'planner.dynamic_geometry': LaunchConfiguration('dynamic_geometry').perform(context),
                'planner.emergency_stop': LaunchConfiguration('emergency_stop').perform(context) == 'true',
                # CARLA's curved roads: reject plans the validator would veto for jerk (off in Gazebo, where
                # it would change a committed Phase 7 result)
                'planner.max_plan_jerk': 35.0 if LaunchConfiguration('simulator').perform(context) == 'carla'
                else 0.0}
            planner_files = [os.path.join(share, 'config', 'risk_calibration.yaml')] if policy == 'risk_aware' else []
            if refine == 'off':
                actions.append(Node(
                    package='av_local_planning', executable='local_planner_node', output='screen',
                    parameters=[vehicle_params, road_file, sim_time, planner_extra] + planner_files))
            else:   # same planner + trajectory refinement (needs av_trajectory_optimization / CasADi)
                actions.append(Node(
                    package='av_trajectory_optimization', executable='refined_local_planner_node',
                    name='local_planner', output='screen',
                    parameters=[vehicle_params, road_file, sim_time, {'refine_mode': refine}, planner_extra]
                    + planner_files))
            controller = LaunchConfiguration('controller').perform(context)
            safety = LaunchConfiguration('safety').perform(context) == 'true'
            fault = LaunchConfiguration('fault').perform(context)
            if fault and not safety:
                raise RuntimeError('fault:=... needs safety:=true')
            if safety:   # Phase 9: independent trajectory validator between planner and controller
                if controller == 'pure_pursuit_node':
                    raise RuntimeError('safety:=true needs a Phase 8 controller (pure_pursuit | stanley | mpc)')
                actions.append(Node(
                    package='av_safety_monitor', executable='trajectory_validator_node', output='screen',
                    parameters=[vehicle_params, road_file, sim_time, {
                        'safety.require_perception': bool(road.get('traffic')),
                        'safety.input_topic': '/fault/trajectory' if fault else '/local_planning/trajectory',
                        'safety.stats_file': LaunchConfiguration('safety_stats').perform(context)}]))
            if fault:   # Phase 9 M4: the fault injector sits in the plan, localization and perception paths
                actions.append(Node(
                    package='av_simulation', executable='fault_injector.py', output='screen',
                    parameters=[sim_time, {
                        'fault': fault,
                        'fault_after': float(LaunchConfiguration('fault_after').perform(context)),
                        'stats_file': LaunchConfiguration('fault_stats').perform(context)}]))
            if controller == 'pure_pursuit_node':   # Phase 4 node (default; Phases 4-7)
                actions.append(Node(
                    package='av_control', executable='pure_pursuit_node', output='screen',
                    parameters=[vehicle_params, sim_time]))
            else:   # Phase 8: pure_pursuit | stanley | mpc behind the common tracking interface
                actions.append(Node(
                    package='av_control', executable='tracking_controller_node', output='screen',
                    parameters=[vehicle_params, sim_time, {
                        'controller': controller,
                        'stats_file': LaunchConfiguration('tracking_stats').perform(context),
                        'model_speed_tau': float(LaunchConfiguration('model_speed_tau').perform(context)),
                        'model_delay': float(LaunchConfiguration('model_delay').perform(context)),
                        'pose_age_compensation':
                            LaunchConfiguration('pose_age_compensation').perform(context) == 'true',
                        'trajectory_topic': '/safety/trajectory' if safety else '/local_planning/trajectory',
                        'odom_timeout': float(LaunchConfiguration('odom_timeout').perform(context))}]))
            if road.get('traffic'):
                actions.append(Node(
                    package='av_perception_sim', executable='traffic_node', output='screen',
                    remappings=[('/perception/predicted_objects', '/perception/predicted_objects_raw')]
                    if fault else [],
                    parameters=[road_file, sim_time, {'gazebo_world': '' if carla else 'empty_test',
                                'ca_when_braking': LaunchConfiguration('ca_when_braking').perform(context) == 'true'}]))
        elif scenario_file:
            scenario_file = os.path.abspath(os.path.expanduser(scenario_file))
            sc = load_scenario(scenario_file)
            media = LaunchConfiguration('media_cameras').perform(context) == 'true'
            world_path = write_scenario_world(
                sc, os.path.join(share, 'worlds', 'empty_test.sdf'),
                os.path.join(tempfile.gettempdir(), f"av_scenario_{sc['name']}.sdf"),
                overview_camera(sc, LaunchConfiguration('media_dir').perform(context),
                                LaunchConfiguration('media_rate').perform(context)) if media else '',
                tex_dir, assets)
            start = tuple(float(v) for v in sc['start'])
            follow = LaunchConfiguration('follow_global_path').perform(context) == 'true'
            actions.append(Node(
                package='av_global_planning', executable='global_planner_node', output='screen',
                parameters=[vehicle_params, scenario_file, sim_time,
                            {'planner.kappa_scale': 0.9 if follow else 1.0}]))
            if follow:   # Phase 10: drive the Hybrid A* path (forward and reverse)
                actions.append(Node(
                    package='av_simulation', executable='global_path_follower.py', output='screen',
                    parameters=[vehicle_params, scenario_file, sim_time]))
        else:
            world_path = base_world
        if carla:   # CARLA replaces Gazebo: the bridge owns the clock, the ego Prius and the traffic actors
            actions.append(Node(
                package='av_simulation', executable='carla_bridge.py', output='screen',
                parameters=[{'road_file': road_file,
                             'carla_host': LaunchConfiguration('carla_host').perform(context),
                             'carla_port': int(LaunchConfiguration('carla_port').perform(context)),
                             'media_dir': LaunchConfiguration('media_dir').perform(context)
                             if LaunchConfiguration('media_cameras').perform(context) == 'true' else '',
                             'weather': LaunchConfiguration('carla_weather').perform(context)}]))
            return actions
        actions.insert(0, IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={
                'gz_args': ('-r ' if LaunchConfiguration('gui').perform(context) != 'false' else '-r -s ')
                + world_path,
                'on_exit_shutdown': 'true'}.items(),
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

    on_gazebo = IfCondition(PythonExpression(["'", LaunchConfiguration('simulator'), "' == 'gazebo'"]))
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen', condition=on_gazebo,
        parameters=[{'config_file': PathJoinSubstitution([sim_share, 'config', 'bridge.yaml'])},
                    sim_time],
    )

    vehicle_interface = Node(
        package='av_vehicle_interface', executable='vehicle_interface_node', output='screen', condition=on_gazebo,
        parameters=[vehicle_params, sim_time, {'rate_hz': 500.0}],
    )

    wheel_odometry = Node(
        package='av_state_estimation', executable='wheel_odometry_node', output='screen', condition=on_gazebo,
        parameters=[vehicle_params, se_params, sim_time],
    )

    # Phase 9 M4: with fault:=..., localization goes through the fault injector
    localization = Node(
        package='av_state_estimation', executable='localization_noise_node', output='screen',
        parameters=[se_params, sim_time],
        remappings=[('/localization/odom', PythonExpression(
            ["'/localization/odom_raw' if '", LaunchConfiguration('fault'), "' else '/localization/odom'"]))],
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
        DeclareLaunchArgument('simulator', default_value='gazebo',
                              description="'gazebo' or 'carla' (road scenarios; CARLA server must be running)"),
        DeclareLaunchArgument('carla_host', default_value='localhost'),
        DeclareLaunchArgument('carla_port', default_value='2000'),
        DeclareLaunchArgument('carla_weather', default_value='ClearNoon',
                              description='carla.WeatherParameters preset, e.g. ClearNoon, ClearSunset, WetNoon'),
        DeclareLaunchArgument('world', default_value='empty_test.sdf',
                              description='World file in av_simulation/worlds'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('gui', default_value='true',
                              description="Gazebo window; 'false' runs the server only (batch runs)"),
        # Phase 10: the Prius meshes are not in the repository (licence unconfirmed; see
        # av_description/meshes/README.md). Default to them only if they were generated locally.
        DeclareLaunchArgument('visual', default_value='mesh' if os.path.isfile(os.path.join(
                                  get_package_share_directory('av_description'), 'meshes', 'prius_hybrid',
                                  'ATTRIBUTION.md')) else 'primitive',
                              description="Vehicle visual: 'mesh' or 'primitive' (default: mesh if generated)"),
        DeclareLaunchArgument('scenario', default_value='',
                              description='Global-planning scenario file (ROS parameter YAML)'),
        DeclareLaunchArgument('margin_policy', default_value='nominal',
                              description='moving-obstacle margins: nominal | worstcase | risk_aware (Phase 7)'),
        DeclareLaunchArgument('dynamic_geometry', default_value='circles', description='circles | boxes'),
        DeclareLaunchArgument('emergency_stop', default_value='false', description='planned emergency stop'),
        DeclareLaunchArgument('ca_when_braking', default_value='false',
                              description='perception: lane-following CA prediction for braking vehicles'),
        DeclareLaunchArgument('controller', default_value='pure_pursuit_node',
                              description='pure_pursuit_node (Phase 4) | pure_pursuit | stanley | mpc (Phase 8)'),
        DeclareLaunchArgument('tracking_stats', default_value='',
                              description='Phase 8 controller node: statistics file'),
        DeclareLaunchArgument('model_speed_tau', default_value='0.0',
                              description='Phase 8: speed lag told to the controllers (identified: 0)'),
        DeclareLaunchArgument('pose_age_compensation', default_value='false',
                              description='Phase 8: extrapolate the pose to now (M4c)'),
        DeclareLaunchArgument('model_delay', default_value='0.0',
                              description='Phase 8: delay compensation (identified: 0)'),
        DeclareLaunchArgument('safety', default_value='false',
                              description='Phase 9: trajectory validator between planner and controller'),
        DeclareLaunchArgument('follow_global_path', default_value='false',
                              description='Phase 10: with scenario:=, send the goal and drive the Hybrid A* '
                                          'path (planned with a 10 % steering reserve)'),
        DeclareLaunchArgument('media_rate', default_value='20', description='Phase 10: media camera rate'),
        DeclareLaunchArgument('scenery', default_value='false',
                              description='Phase 10 media: car-shaped traffic, textured road, kerbs, trees, '
                                          'buildings (visual only; collisions and poses unchanged)'),
        DeclareLaunchArgument('media_assets', default_value='',
                              description='with scenery:=true: folder from tools/fetch_media_assets.py (CC0 '
                                          'photo textures and sky); empty = procedural textures only'),
        DeclareLaunchArgument('media_cameras', default_value='false',
                              description='Phase 10: chase + top-down cameras saving frames (README media)'),
        DeclareLaunchArgument('media_dir', default_value='/tmp/av_media',
                              description='Phase 10: where the media cameras save frames'),
        DeclareLaunchArgument('odom_timeout', default_value='0.3',
                              description='Phase 9 M4: controller stops if the pose is older (0 = off); '
                                          'normal pose age is <= 20 ms (Phase 8 M4d)'),
        DeclareLaunchArgument('fault', default_value='',
                              description='Phase 9 M4: inject fault F1..F7 (needs safety:=true)'),
        DeclareLaunchArgument('fault_after', default_value='15.0',
                              description='Phase 9 M4: seconds after the first plan'),
        DeclareLaunchArgument('fault_stats', default_value='', description='Phase 9 M4: fault statistics file'),
        DeclareLaunchArgument('safety_stats', default_value='',
                              description='Phase 9 validator: statistics file'),
        DeclareLaunchArgument('refine', default_value='off',
                              description="trajectory refinement: off | triggered | always"),
        DeclareLaunchArgument('road_scenario', default_value='',
                              description='Road scenario file: Frenet planner + Pure Pursuit drive the car'),
        gz_resource_path,
        OpaqueFunction(function=scenario_setup),
        robot_state_publisher, bridge, vehicle_interface,
        wheel_odometry, localization, gt_frame, rviz_node,
    ])
