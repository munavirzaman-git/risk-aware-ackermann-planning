#!/usr/bin/env python3
"""Map the straight-road scenarios onto a real CARLA road (simulator:=carla).

  python3 tools/carla/make_carla_scenarios.py [--map Town04] [--host localhost --port 2000]

The Gazebo road scenarios use a straight reference line along x (lane 0 centre at y = 0, lane 1 at
y = lane_width); obstacles are given in that frame and traffic in road coordinates (lane, s). This tool
  1. searches the CARLA map for the straightest section of a driving lane that has a same-direction lane on
     its left for the whole length (>= the scenario road + margin), away from junctions where possible;
  2. warps each straight scenario onto it: reference line = that lane's centre (ROS frame), lane width =
     CARLA's, obstacles and the start pose carried along (s, d) -> world; traffic unchanged (road coords);
  3. writes src/av_simulation/carla_scenarios/<name>.yaml with road.carla_map set.
Curved scenarios (reference line not straight) are skipped. Needs a running CARLA server (map data only).
"""

import argparse
import glob
import math
import os

import carla
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'src', 'av_simulation')


def ros_xy(loc):
    return loc.x, -loc.y


def same_dir_left(wp):
    left = wp.get_left_lane()
    if left is None or left.lane_type != carla.LaneType.Driving:
        return None
    return left if left.lane_id * wp.lane_id > 0 else None


def walk(wp, length, step=1.0):
    """Follow the lane for `length` m; at forks take the successor that keeps the heading."""
    pts, cur, junction_m = [wp], wp, 0.0
    for _ in range(int(length / step)):
        nxt = cur.next(step)
        if not nxt:
            return None, None
        h = cur.transform.rotation.yaw
        cur = min(nxt, key=lambda w: abs((w.transform.rotation.yaw - h + 180) % 360 - 180))
        if cur.is_junction:
            junction_m += step
        pts.append(cur)
    return pts, junction_m


def score_section(pts, junction_m):
    """None if unusable; else (cost, max curvature) - straighter, flatter, fewer junction metres is better."""
    yaws = [math.radians(p.transform.rotation.yaw) for p in pts]
    turn = [abs(math.remainder(b - a, 2 * math.pi)) for a, b in zip(yaws, yaws[1:])]
    kmax = max(sum(turn[i:i + 10]) / 10.0 for i in range(0, len(turn) - 10, 10))  # rad/m over 10 m windows
    if kmax > 1.0 / 120.0:
        return None
    for p in pts[::10]:
        if same_dir_left(p) is None:
            return None
    zs = [p.transform.location.z for p in pts]
    slope = max(abs(b - a) / 10.0 for a, b in zip(zs[::10], zs[10::10]))
    if slope > 0.05:
        return None
    return sum(turn) + 0.02 * junction_m + 2.0 * slope, kmax


def curvature_stats(xs, ys):
    """max |kappa| and max |dkappa/ds| of a 1 m polyline (finite differences, 5 m stencil)."""
    h = [math.atan2(ys[i + 5] - ys[i], xs[i + 5] - xs[i]) for i in range(0, len(xs) - 5)]
    k = [math.remainder(h[i + 5] - h[i], 2 * math.pi) / 5.0 for i in range(0, len(h) - 5)]
    dk = [(k[i + 5] - k[i]) / 5.0 for i in range(0, len(k) - 5)]
    return max(abs(v) for v in k), max(abs(v) for v in dk)


def smooth(xs, ys, sigma=4.0):
    """Gaussian smoothing of the reference line (1 m samples), ends padded by linear extrapolation.
    OpenDRIVE curvature changes in steps between geometry pieces and the float32 waypoint positions add
    noise; the planner's Frenet -> Cartesian conversion uses dkappa/ds, so off-centre (lane 1) plans got
    acceleration noise of about +-1 m/s^2 per 0.1 s and the validator vetoed jerk (44.8 m/s^3)."""
    import numpy as np
    x, y = np.asarray(xs, float), np.asarray(ys, float)
    n, pad = len(x), int(4 * sigma)
    xp = np.concatenate([x[0] - np.arange(pad, 0, -1) * (x[1] - x[0]), x, x[-1] + np.arange(1, pad + 1) * (x[-1] - x[-2])])
    yp = np.concatenate([y[0] - np.arange(pad, 0, -1) * (y[1] - y[0]), y, y[-1] + np.arange(1, pad + 1) * (y[-1] - y[-2])])
    t = np.arange(-pad, pad + 1)
    w = np.exp(-0.5 * (t / sigma) ** 2)
    w /= w.sum()
    sx, sy = np.convolve(xp, w, 'valid'), np.convolve(yp, w, 'valid')
    dev = float(np.max(np.hypot(sx - x, sy - y)))
    return [float(v) for v in sx], [float(v) for v in sy], dev   # plain floats: yaml cannot dump numpy


def resample(xs, ys, ds=1.0):
    out_x, out_y, s_acc = [xs[0]], [ys[0]], 0.0
    target = ds
    for i in range(1, len(xs)):
        seg = math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
        while s_acc + seg >= target and seg > 1e-9:
            t = (target - s_acc) / seg
            out_x.append(xs[i - 1] + t * (xs[i] - xs[i - 1]))
            out_y.append(ys[i - 1] + t * (ys[i] - ys[i - 1]))
            target += ds
        s_acc += seg
    return out_x, out_y


class Frame:
    """Reference polyline (1 m samples): (s, d) -> world, heading."""

    def __init__(self, xs, ys):
        self.x, self.y = xs, ys

    def at(self, s):
        i = max(0, min(len(self.x) - 2, int(s)))
        t = s - i
        x = self.x[i] + t * (self.x[i + 1] - self.x[i])
        y = self.y[i] + t * (self.y[i + 1] - self.y[i])
        h = math.atan2(self.y[i + 1] - self.y[i], self.x[i + 1] - self.x[i])
        return x, y, h

    def warp(self, s, d, yaw=0.0):
        x, y, h = self.at(s)
        return x - math.sin(h) * d, y + math.cos(h) * d, yaw + h


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='Town04')
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=2000)
    ap.add_argument('--length', type=float, default=0.0, help='section length [m] (default: longest scenario + 20)')
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(SRC, 'road_scenarios', '*.yaml'))
                   + glob.glob(os.path.join(SRC, 'traffic_scenarios', '*.yaml')))
    scen = []
    for f in files:
        road = yaml.safe_load(open(f))['/**']['ros__parameters']['road']
        if max(abs(v) for v in road['y']) > 1e-6:
            print(f'  skip {os.path.basename(f)}: reference line not straight')
            continue
        scen.append((f, road))
    need = args.length or max(r['x'][-1] - r['x'][0] for _, r in scen) + 20.0

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    if not world.get_map().name.endswith(args.map):
        print(f'loading {args.map} ...')
        world = client.load_world(args.map)
    cmap = world.get_map()
    best = None
    cands = [w for w in cmap.generate_waypoints(25.0)
             if w.lane_type == carla.LaneType.Driving and not w.is_junction and w.lane_width >= 3.0
             and same_dir_left(w) is not None]
    print(f'=== {args.map}: {len(cands)} candidate start points, need {need:.0f} m')
    for w in cands:
        pts, jm = walk(w, need)
        if pts is None:
            continue
        sc = score_section(pts, jm)
        if sc and (best is None or sc[0] < best[0]):
            best = (sc[0], sc[1], pts, jm)
    if best is None:
        raise SystemExit(f'no {need:.0f} m section with a same-direction left lane on {args.map}')
    cost, kmax, pts, jm = best
    p0 = pts[0]
    lw = p0.lane_width
    print(f'  chosen: road {p0.road_id} lane {p0.lane_id} at ({p0.transform.location.x:.1f}, '
          f'{p0.transform.location.y:.1f}), lane width {lw:.2f} m, min radius {1 / max(kmax, 1e-9):.0f} m, '
          f'{jm:.0f} m in junctions, total turn {math.degrees(cost - 0.02 * jm):.1f} deg (approx)')
    # the lane is walked in 1 m steps ON the OpenDRIVE geometry, so the points are already 1 m apart.
    # (The first version walked 2 m and resampled to 1 m: every other vertex had no heading change, the
    # curvature alternated 0 / 2k, and the planner's plans showed jerk spikes the validator vetoed.)
    xs, ys = zip(*(ros_xy(p.transform.location) for p in pts))
    k0, dk0 = curvature_stats(list(xs), list(ys))
    sx, sy, dev = smooth(list(xs), list(ys))
    rx, ry = resample(sx, sy)                     # back to exactly 1 m spacing after smoothing
    k1, dk1 = curvature_stats(rx, ry)
    print(f'  reference smoothed (Gaussian sigma 4 m): max offset from the lane centre {dev * 100:.1f} cm; '
          f'max |kappa| {k0:.4f} -> {k1:.4f} 1/m, max |dkappa/ds| {dk0:.5f} -> {dk1:.5f} 1/m^2')
    rz = [p.transform.location.z for p in pts]
    frame = Frame(rx, ry)

    out_dir = os.path.join(SRC, 'carla_scenarios')
    os.makedirs(out_dir, exist_ok=True)
    for f, road in scen:
        doc = yaml.safe_load(open(f))
        r = doc['/**']['ros__parameters']['road']
        scale = lw / float(r['lane_width'])            # keep lateral positions in lane units
        x0 = float(r['x'][0])
        n = int(round(r['x'][-1] - x0)) + 1
        r['x'] = [round(v, 3) for v in rx[:n]]
        r['y'] = [round(v, 3) for v in ry[:n]]
        r['lane_width'] = round(lw, 3)
        sx, sy, syaw = frame.warp(float(road['start'][0]) - x0, float(road['start'][1]) * scale,
                                  float(road['start'][2]))
        r['start'] = [round(sx, 3), round(sy, 3), round(syaw, 5)] + list(road['start'][3:])
        ob = r.get('obstacles')
        if ob and ob.get('x'):
            new = [frame.warp(x - x0, y * scale, yaw) for x, y, yaw in zip(ob['x'], ob['y'], ob['yaw'])]
            ob['x'] = [round(p[0], 3) for p in new]
            ob['y'] = [round(p[1], 3) for p in new]
            ob['yaw'] = [round(p[2], 5) for p in new]
        r['carla_map'] = args.map
        r['carla_z'] = [round(v, 2) for v in rz[:n]]     # road height, for placing actors on the right level
        r['name'] = 'carla_' + r['name']
        out = os.path.join(out_dir, os.path.basename(f))
        with open(out, 'w') as fo:
            fo.write(f'# {os.path.basename(f)} warped onto {args.map} road {p0.road_id} lane {p0.lane_id} '
                     f'(tools/carla/make_carla_scenarios.py)\n')
            yaml.safe_dump(doc, fo, default_flow_style=None, sort_keys=False, width=1000)
        print(f'  wrote {os.path.relpath(out)}')


if __name__ == '__main__':
    main()
