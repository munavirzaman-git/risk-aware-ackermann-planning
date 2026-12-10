#!/usr/bin/env python3
"""CARLA <-> ROS 2 bridge for the road scenarios (sim.launch.py simulator:=carla).

CARLA takes Gazebo's place; the planner, validator, controller, traffic and localization nodes are unchanged.
  - CARLA runs synchronous (fixed dt); this node ticks it, paced to real time, and publishes /clock.
  - Ego: a CARLA vehicle (default vehicle.toyota.prius) spawned at the scenario start. Commands from
    /control/ackermann_cmd (steering angle, speed, acceleration) go to CARLA's built-in Ackermann controller.
  - /ground_truth/odom and /vehicle/odom: the ego's REAR-AXLE pose (base_link, as in Gazebo) and body twist.
  - Static obstacles of the scenario become parked vehicles; /traffic/ground_truth (traffic_node) is mirrored
    onto kinematic CARLA vehicles (physics off), so traffic follows exactly the same script as in Gazebo.
Frames: ROS x = CARLA x, ROS y = -CARLA y, ROS yaw = -CARLA yaw (CARLA is left-handed, degrees).
Run with a Python that has the carla wheel and sees ROS (e.g. a venv made with --system-site-packages).
"""

import math
import random
import time

import carla
import rclpy
import yaml
from ackermann_msgs.msg import AckermannDriveStamped
from av_interfaces.msg import PredictedObjects
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

TRAFFIC_BLUEPRINTS = ['vehicle.audi.a2', 'vehicle.citroen.c3', 'vehicle.mini.cooper_s', 'vehicle.nissan.micra',
                      'vehicle.seat.leon', 'vehicle.toyota.prius', 'vehicle.lincoln.mkz_2020',
                      'vehicle.mercedes.coupe_2020', 'vehicle.dodge.charger_2020', 'vehicle.audi.tt']


def to_carla(x, y, yaw, z=0.0):
    return carla.Transform(carla.Location(x=x, y=-y, z=z), carla.Rotation(yaw=-math.degrees(yaw)))


def yaw_quat(yaw):
    return math.sin(0.5 * yaw), math.cos(0.5 * yaw)


class CarlaBridge(Node):
    def __init__(self):
        super().__init__('carla_bridge')
        road_file = self.declare_parameter('road_file', '').value
        host = self.declare_parameter('carla_host', 'localhost').value
        port = int(self.declare_parameter('carla_port', 2000).value)
        self.dt = float(self.declare_parameter('dt', 0.02).value)
        self.real_time = bool(self.declare_parameter('real_time', True).value)
        self.ego_bp = self.declare_parameter('ego_blueprint', 'vehicle.toyota.prius').value
        self.max_accel = float(self.declare_parameter('max_accel', 6.0).value)
        self.steer_rate = float(self.declare_parameter('steer_rate', 0.6).value)   # vehicle.max_steer_rate
        # wall seconds to hold the world at t = 0 (clock and odometry published, CARLA not ticked) so the
        # stack and the run monitor are up before the car moves. Gazebo's own start-up gave this for free;
        # without it the monitor started after the overtake (blocked_lane_3: "min clearance 74.5 m").
        self.start_delay = float(self.declare_parameter('start_delay', 8.0).value)
        # 'own' (default): speed PI -> throttle/brake + rate-limited steering, here in the bridge.
        # 'carla': CARLA's built-in Ackermann controller; it braked too weakly (brake 0.01-0.18 while the
        # safe stop commanded 6 m/s^2), the car overran the safe-stop path and the tracker turned it round.
        self.low_level = self.declare_parameter('low_level', 'own').value
        # gains raised after the first CARLA run: 0.25 / 0.05 left ~1 m/s of lag and a 1.02 m consistency veto
        self.kp = float(self.declare_parameter('speed_kp', 0.5).value)       # pedal per m/s of speed error
        self.ki = float(self.declare_parameter('speed_ki', 0.15).value)      # pedal per m of integrated error
        self.k_ff = float(self.declare_parameter('speed_ff', 0.03).value)    # pedal per m/s held (drag)
        self.brake_gain = float(self.declare_parameter('brake_gain', 2.0).value)
        self.breakaway = float(self.declare_parameter('breakaway_throttle', 0.25).value)
        self.i_err = 0.0
        self.steer_now = 0.0
        # C4 media: chase + top cameras saving JPEG frames (media_dir set by sim.launch.py media_cameras:=true)
        self.media_dir = self.declare_parameter('media_dir', '').value
        self.media_rate = float(self.declare_parameter('media_rate', 25.0).value)   # 25 Hz = every 2nd tick
        self.follow_spectator = bool(self.declare_parameter('follow_spectator', True).value)
        # HD media (record_carla_media.sh HD=1): Full HD chase camera, 720x1280 top camera (picture in picture)
        self.media_hd = bool(self.declare_parameter('media_hd', False).value)
        self.media_4k = bool(self.declare_parameter('media_4k', False).value)   # 3840x2160 chase, 1080x1920 top
        # CARLA's default camera motion blur (0.45) smears the road and the car itself in the clips
        self.motion_blur = float(self.declare_parameter('media_motion_blur', 0.0).value)
        weather = self.declare_parameter('weather', 'ClearNoon').value
        # first CARLA clip (ClearNoon): the road came out almost white; darker auto-exposure target
        self.exposure = float(self.declare_parameter('exposure_compensation', -1.0).value)
        self.ego_color = self.declare_parameter('ego_color', '225,225,228').value   # silver, like the Gazebo Prius
        with open(road_file) as f:
            self.road = yaml.safe_load(f)['/**']['ros__parameters']['road']
        map_name = self.road.get('carla_map', 'Town04')

        self.client = carla.Client(host, port)
        self.client.set_timeout(60.0)
        self.world = self.client.get_world()
        if not self.world.get_map().name.endswith(map_name):
            self.get_logger().info(f'loading {map_name} ...')
            self.world = self.client.load_world(map_name)
        self.map = self.world.get_map()
        self.original_settings = self.world.get_settings()
        s = self.world.get_settings()
        s.synchronous_mode = True
        s.fixed_delta_seconds = self.dt
        self.world.apply_settings(s)
        if weather and hasattr(carla.WeatherParameters, weather):
            self.world.set_weather(getattr(carla.WeatherParameters, weather))
        for a in self.world.get_actors().filter('sensor.camera.rgb'):   # leftover media cameras of ours
            if a.attributes.get('role_name') == 'av_media':
                a.destroy()
        for a in self.world.get_actors().filter('vehicle.*'):   # leftovers of a killed earlier run of ours
            if a.attributes.get('role_name') in ('hero', 'scenario'):
                a.destroy()
        self.world.tick()

        self.actors = []
        self.cameras = []
        self.spawn_obstacles()
        self.spawn_ego()
        if self.media_dir:
            self.spawn_cameras()
        self.traffic = {}            # object id -> actor
        self.last_traffic = None
        self.cmd = None
        self.t0 = None
        self.sim_t = 0.0
        self.step = 0
        self.last_pose = None

        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.gt_pub = self.create_publisher(Odometry, '/ground_truth/odom', 20)
        self.odom_pub = self.create_publisher(Odometry, '/vehicle/odom', 20)
        self.create_subscription(AckermannDriveStamped, '/control/ackermann_cmd', self.on_cmd, 10)
        self.create_subscription(PredictedObjects, '/traffic/ground_truth', self.on_traffic, 10)

    # ------------------------------------------------------------------------------------------ setup
    def road_z_hint(self, x, y):
        """Height of the nearest scenario-road sample (carla_z): picks the right level under overpasses."""
        xs, ys, zs = self.road['x'], self.road['y'], self.road.get('carla_z')
        if not zs:
            return 0.0
        i = min(range(0, len(xs), 5), key=lambda k: (xs[k] - x) ** 2 + (ys[k] - y) ** 2)
        return zs[min(i, len(zs) - 1)]

    def ground_z(self, x, y, hint=None):
        z0 = self.road_z_hint(x, y) if hint is None else hint
        wp = self.map.get_waypoint(carla.Location(x=x, y=-y, z=z0), project_to_road=True)
        return wp.transform.location.z if wp else z0

    def spawn_static(self, bp_name, x, y, yaw):
        bp = self.world.get_blueprint_library().find(bp_name)
        if bp.has_attribute('role_name'):
            bp.set_attribute('role_name', 'scenario')
        a = self.world.try_spawn_actor(bp, to_carla(x, y, yaw, self.ground_z(x, y) + 0.05))
        if a is not None:
            a.set_simulate_physics(False)
            self.actors.append(a)
        return a

    def spawn_obstacles(self):
        ob = self.road.get('obstacles') or {}
        rng = random.Random(1)
        for i, (x, y, yaw) in enumerate(zip(ob.get('x', []), ob.get('y', []), ob.get('yaw', []))):
            if self.spawn_static(rng.choice(TRAFFIC_BLUEPRINTS), x, y, yaw) is None:
                self.get_logger().warn(f'obstacle {i}: spawn failed at ({x:.1f}, {y:.1f})')

    def spawn_ego(self):
        x, y, yaw = (float(v) for v in self.road['start'][:3])
        v0 = float(self.road['start'][3]) if len(self.road['start']) > 3 else 0.0
        bp = self.world.get_blueprint_library().find(self.ego_bp)
        bp.set_attribute('role_name', 'hero')
        if self.ego_color and bp.has_attribute('color'):
            bp.set_attribute('color', self.ego_color)
        self.ego = self.world.spawn_actor(bp, to_carla(x, y, yaw, self.ground_z(x, y) + 0.4))
        self.actors.append(self.ego)
        self.world.tick()
        # rear-axle offset in the actor frame (CARLA's actor origin is not the rear axle)
        pc = self.ego.get_physics_control()
        tf = self.ego.get_transform()
        rear = [w.position for w in pc.wheels[2:4]]                     # cm, world frame
        rx = 0.005 * (rear[0].x + rear[1].x) - tf.location.x
        ry = 0.005 * (rear[0].y + rear[1].y) - tf.location.y
        c, s = math.cos(math.radians(tf.rotation.yaw)), math.sin(math.radians(tf.rotation.yaw))
        self.rear_off = (c * rx + s * ry, -s * rx + c * ry)              # actor frame (CARLA axes)
        front = [w.position for w in pc.wheels[0:2]]
        wb = math.hypot(0.005 * (front[0].x + front[1].x) - 0.005 * (rear[0].x + rear[1].x),
                        0.005 * (front[0].y + front[1].y) - 0.005 * (rear[0].y + rear[1].y))
        self.max_steer_deg = pc.wheels[0].max_steer_angle
        self.get_logger().info(f'ego {self.ego_bp}: wheelbase {wb:.3f} m, rear axle {self.rear_off[0]:+.2f} m '
                               f'from actor origin, max steer {pc.wheels[0].max_steer_angle:.1f} deg')
        # place the REAR AXLE on the scenario start, then give the scenario's initial speed
        ox, oy = self.rear_off
        cy, sy = math.cos(-yaw), math.sin(-yaw)                          # CARLA yaw = -ROS yaw
        tf = to_carla(x, y, yaw, self.ground_z(x, y) + 0.4)
        tf.location.x -= cy * ox - sy * oy
        tf.location.y -= sy * ox + cy * oy
        self.ego.set_transform(tf)
        self.ego.set_target_velocity(carla.Vector3D(x=v0 * math.cos(yaw), y=-v0 * math.sin(yaw), z=0.0))
        self.hold_speed = v0

    def spawn_cameras(self):
        """Chase camera behind the car and a top-down camera, rigidly attached, saving JPEG frames.
        The top camera is portrait (image top = car forward); the media script rotates it so that
        forward is to the right, as in the Gazebo clips."""
        import os
        lib = self.world.get_blueprint_library()
        # HD renders the chase view at 4/3 size (2560x1440); the media script scales it down to 1920x1080,
        # which acts as anti-aliasing (sharper edges than rendering at 1080p directly)
        cw, ch, tw, th = ((3840, 2160, 1080, 1920) if self.media_4k else
                          (2560, 1440, 720, 1280) if self.media_hd else (960, 540, 540, 960))
        # HD/4K: raw BGRA frames (lossless, fast to write). PNG was tried first: encoding it in the callback
        # slowed the simulation to about 1 frame per wall-clock second, so the runs did not finish.
        ext = 'raw' if (self.media_hd or self.media_4k) else 'jpg'
        specs = [('chase', cw, ch, 90, carla.Transform(carla.Location(x=-7.0, z=3.4), carla.Rotation(pitch=-14))),
                 ('top', tw, th, 60, carla.Transform(carla.Location(x=1.4, z=32.0), carla.Rotation(pitch=-90)))]
        for name, w, h, fov, tf in specs:
            out = os.path.join(self.media_dir, name)
            os.makedirs(out, exist_ok=True)
            bp = lib.find('sensor.camera.rgb')
            bp.set_attribute('image_size_x', str(w))
            bp.set_attribute('image_size_y', str(h))
            bp.set_attribute('fov', str(fov))
            bp.set_attribute('sensor_tick', str(1.0 / self.media_rate))
            if bp.has_attribute('exposure_compensation'):
                bp.set_attribute('exposure_compensation', str(self.exposure))
            if bp.has_attribute('motion_blur_intensity'):
                bp.set_attribute('motion_blur_intensity', str(self.motion_blur))
            if bp.has_attribute('role_name'):
                bp.set_attribute('role_name', 'av_media')
            cam = self.world.spawn_actor(bp, tf, attach_to=self.ego)
            if ext == 'raw':
                cam.listen(lambda img, d=out: self.save_raw(img, d))
            else:
                cam.listen(lambda img, d=out: img.save_to_disk(os.path.join(d, f'{img.frame:08d}.jpg')))
            self.cameras.append(cam)
        self.get_logger().info(f'media cameras: chase {cw}x{ch}, top {tw}x{th}, {ext}, motion blur {self.motion_blur} '
                               f'at {self.media_rate:.0f} Hz -> '
                               f'{self.media_dir}')

    @staticmethod
    def save_raw(img, d):
        import os
        with open(os.path.join(d, f'{img.frame:08d}.raw'), 'wb') as f:
            f.write(img.raw_data)   # BGRA, width x height x 4 bytes

    def update_spectator(self):
        """Keep CARLA's own view (window, if the server has one) behind the ego car."""
        tf = self.ego.get_transform()
        yaw = math.radians(tf.rotation.yaw)
        loc = tf.location + carla.Location(x=-9.0 * math.cos(yaw), y=-9.0 * math.sin(yaw), z=4.0)
        self.world.get_spectator().set_transform(carla.Transform(loc, carla.Rotation(pitch=-15, yaw=tf.rotation.yaw)))

    # ------------------------------------------------------------------------------------------ ROS in
    def on_cmd(self, msg):
        self.cmd = msg.drive

    def on_traffic(self, msg):
        self.last_traffic = msg

    # ------------------------------------------------------------------------------------------ loop
    def apply_control(self):
        if self.low_level == 'own':
            self.apply_own_control()
            return
        if self.cmd is None:   # before the first command: hold the start speed, straight
            ctrl = carla.VehicleAckermannControl(steer=0.0, steer_speed=0.0, speed=self.hold_speed,
                                                 acceleration=3.0, jerk=0.0)
        else:
            # the tracking controller sends speed + steering only (acceleration 0): the speed profile is
            # already smooth, so give CARLA's speed loop the full braking authority (safe stop: 6 m/s^2)
            a = abs(float(self.cmd.acceleration)) if self.cmd.acceleration else self.max_accel
            ctrl = carla.VehicleAckermannControl(
                steer=-float(self.cmd.steering_angle),                   # ROS left-positive -> CARLA right-positive
                steer_speed=self.steer_rate,                             # actuator limit, as in Gazebo
                speed=max(0.0, float(self.cmd.speed)),
                acceleration=min(self.max_accel, max(0.5, a)), jerk=0.0)
        self.ego.apply_ackermann_control(ctrl)

    def warmup_steer(self):
        """Before the stack's first command: pure pursuit on the start lane, so the car follows the road's
        curve. (Driving straight on Town04's R 180 m bend until the first plan arrived put the car 1.07 m
        off the plan at t = 0.9 s: a consistency veto.)"""
        if self.last_pose is None:
            return 0.0
        x, y, yaw, _ = self.last_pose
        xs, ys = self.road['x'], self.road['y']
        if not hasattr(self, 'd0'):
            i = min(range(len(xs) - 1), key=lambda k: (xs[k] - x) ** 2 + (ys[k] - y) ** 2)
            h = math.atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i])
            self.d0 = -math.sin(h) * (x - xs[i]) + math.cos(h) * (y - ys[i])   # keep the start offset
        i = min(range(len(xs) - 1), key=lambda k: (xs[k] - x) ** 2 + (ys[k] - y) ** 2)
        j = min(len(xs) - 2, i + 10)                                            # 10 m look-ahead
        h = math.atan2(ys[j + 1] - ys[j], xs[j + 1] - xs[j])
        tx, ty = xs[j] - math.sin(h) * self.d0, ys[j] + math.cos(h) * self.d0
        alpha = math.atan2(ty - y, tx - x) - yaw
        ld = math.hypot(tx - x, ty - y)
        return math.atan2(2.0 * 2.865 * math.sin(alpha), max(ld, 1.0))

    def apply_own_control(self):
        v = self.last_pose[3] if self.last_pose else self.hold_speed
        v_cmd = self.hold_speed if self.cmd is None else max(0.0, float(self.cmd.speed))
        steer_cmd = self.warmup_steer() if self.cmd is None else float(self.cmd.steering_angle)
        e = v_cmd - v
        self.i_err = max(-20.0, min(20.0, self.i_err + e * self.dt))
        u = self.k_ff * v_cmd + self.kp * e + self.ki * self.i_err
        # standstill hold only for a real stop command. The first version held below 0.05 m/s: in hard_brake
        # the planner commanded a 0.04-0.05 m/s creep to start moving again, the bridge braked (or gave
        # throttle 0.05, too little to move the car) and the Prius stood still for 150 s.
        if v_cmd < 0.01 and v < 0.5:
            throttle, brake, self.i_err = 0.0, 1.0, 0.0
        elif u >= 0.0:
            throttle, brake = min(1.0, u), 0.0
            if v_cmd > 0.02 and v < 0.2:       # break-away from standstill: enough throttle to move
                throttle = max(throttle, self.breakaway)
        else:
            throttle, brake = 0.0, min(1.0, -self.brake_gain * u)
            self.i_err = min(self.i_err, 0.0) if e < 0 else self.i_err    # no wind-up against the brake
        step = self.steer_rate * self.dt          # actuator rate limit, as in Gazebo
        self.steer_now += max(-step, min(step, steer_cmd - self.steer_now))
        max_steer = math.radians(self.max_steer_deg)
        self.ego.apply_control(carla.VehicleControl(
            throttle=throttle, brake=brake, steer=max(-1.0, min(1.0, -self.steer_now / max_steer))))

    def mirror_traffic(self):
        msg = self.last_traffic
        if msg is None:
            return
        # /traffic/ground_truth comes at 10 Hz (traffic_node's perception tick) while CARLA ticks at 50 Hz and
        # the cameras run at 25 Hz: placing the cars only at each message made them move in 0.1 s steps.
        # Extrapolate each car from its last state with its velocity to the time of this tick.
        age = (self.sim_t + self.dt) - (msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec)
        age = min(max(age, 0.0), 0.3)
        for obj in msg.objects:
            if not obj.states:
                continue
            s0 = obj.states[0]
            x, y, yaw = s0.x + s0.vx * age, s0.y + s0.vy * age, s0.yaw
            a = self.traffic.get(obj.id)
            if a is None:
                bp = TRAFFIC_BLUEPRINTS[obj.id % len(TRAFFIC_BLUEPRINTS)]
                a = self.spawn_static(bp, x, y, yaw)
                if a is None:
                    continue
                self.traffic[obj.id] = a
            hint = self.ego.get_transform().location.z      # traffic is near the ego: same level
            a.set_transform(to_carla(x, y, yaw, self.ground_z(x, y, hint) + 0.05))

    def publish_state(self, sim_t):
        stamp = Time(seconds=sim_t).to_msg()
        self.clock_pub.publish(Clock(clock=stamp))
        tf = self.ego.get_transform()
        cyaw = math.radians(tf.rotation.yaw)
        c, s = math.cos(cyaw), math.sin(cyaw)
        ox, oy = self.rear_off
        rx, ry = tf.location.x + c * ox - s * oy, tf.location.y + s * ox + c * oy
        yaw = -cyaw
        v = self.ego.get_velocity()
        w = self.ego.get_angular_velocity()                              # deg/s, CARLA frame
        vx_w, vy_w = v.x, -v.y                                           # ROS world frame
        wz = -math.radians(w.z)
        # velocity at the rear axle: v_rear = v_origin + w x r_origin->rear (planar, ROS world frame)
        rox, roy = rx - tf.location.x, -(ry - tf.location.y)
        vx_w, vy_w = vx_w - wz * roy, vy_w + wz * rox
        vb_x = math.cos(yaw) * vx_w + math.sin(yaw) * vy_w
        vb_y = -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w
        self.last_pose = (rx, -ry, yaw, vb_x)
        qz, qw = yaw_quat(yaw)
        for pub, frame in ((self.gt_pub, 'odom_gt'), (self.odom_pub, 'odom')):
            m = Odometry()
            m.header.stamp = stamp
            m.header.frame_id = frame
            m.child_frame_id = 'base_link'
            m.pose.pose.position.x, m.pose.pose.position.y = rx, -ry
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = qz, qw
            m.twist.twist.linear.x, m.twist.twist.linear.y = vb_x, vb_y
            m.twist.twist.angular.z = wz
            pub.publish(m)

    def diagnose(self, sim_t):
        """Once per second: ego vs the scenario road (rear axle), speed, last command."""
        p = self.last_pose
        if p is None:
            return
        x, y, yaw, v = p
        xs, ys = self.road['x'], self.road['y']
        i = min(range(len(xs) - 1), key=lambda k: (xs[k] - x) ** 2 + (ys[k] - y) ** 2)
        h = math.atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i])
        d = -math.sin(h) * (x - xs[i]) + math.cos(h) * (y - ys[i])
        dh = math.degrees(math.remainder(yaw - h, 2 * math.pi))
        c = self.cmd
        cmd = f'cmd v {c.speed:.2f} steer {c.steering_angle:+.3f}' if c is not None else 'no cmd yet'
        ctl = self.ego.get_control()
        self.get_logger().info(
            f't {sim_t:6.1f}  s {i:4d} m  lateral {d:+6.2f} m  heading err {dh:+6.1f} deg  v {v:5.2f}  {cmd}  '
            f'(CARLA throttle {ctl.throttle:.2f} brake {ctl.brake:.2f} steer {ctl.steer:+.2f})')

    def run(self):
        hold_until = time.monotonic() + self.start_delay
        self.get_logger().info(f'holding the world at t = 0 for {self.start_delay:.0f} s (stack start-up)')
        while rclpy.ok() and time.monotonic() < hold_until:
            self.publish_state(0.0)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.cmd = None                        # commands computed at t = 0 are stale once the clock runs
        self.get_logger().info('running')
        wall0 = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            self.mirror_traffic()
            self.apply_control()
            self.world.tick()
            snap = self.world.get_snapshot()
            if self.t0 is None:
                self.t0 = snap.timestamp.elapsed_seconds - self.dt
            sim_t = snap.timestamp.elapsed_seconds - self.t0
            self.sim_t = sim_t
            self.publish_state(sim_t)
            if self.follow_spectator:
                self.update_spectator()
            if self.step % int(round(1.0 / self.dt)) == 0:
                self.diagnose(sim_t)
            self.step += 1
            if self.real_time:
                ahead = sim_t - (time.monotonic() - wall0)
                if ahead > 0:
                    time.sleep(ahead)
            for _ in range(5):   # let subscribers' callbacks in between ticks
                rclpy.spin_once(self, timeout_sec=0.0)

    def shutdown(self):
        try:
            for c in self.cameras:
                c.stop()
                c.destroy()
            for a in self.actors:
                a.destroy()
            self.world.apply_settings(self.original_settings)   # back to asynchronous for other users
        except Exception as e:  # noqa: BLE001
            print(f'carla_bridge shutdown: {e}')


def main():
    rclpy.init()
    node = CarlaBridge()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception as e:  # noqa: BLE001  (Ctrl-C from ros2 launch shuts the context down mid-spin)
        if rclpy.ok():
            raise
        print(f'carla_bridge: stopped ({type(e).__name__})')
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
