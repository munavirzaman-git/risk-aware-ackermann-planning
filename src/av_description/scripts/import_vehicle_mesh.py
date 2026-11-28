#!/usr/bin/env python3
"""Import the Gazebo Fuel "Prius Hybrid" visual mesh into av_description.

The Fuel model ships ONE OBJ (centimetres, forward = -y, left = +x, up = +z) that holds the
body, interior, windows, steering wheel, both front wheels and both rear wheels together.
URDF cannot select sub-meshes, so this script splits it into separate OBJ files expressed in
the ROS / av_core convention:

  * metres, x forward, y left, z up
  * body.obj        : origin at the REAR-AXLE CENTRE on the ground plane (= base_link)
  * wheel_{fl,fr,rl,rr}.obj : each centred on its own wheel centre (= the wheel link frame)

Materials and textures are copied next to the meshes. Measured geometry is printed so the
vehicle parameters can match the visual exactly. The output is a modified version of the
original asset; ATTRIBUTION.md records source, author, licence and the modifications.

Usage:
  python3 src/av_description/scripts/import_vehicle_mesh.py \
      "$HOME/.gz/fuel/fuel.gazebosim.org/openrobotics/models/prius hybrid/3" \
      src/av_description/meshes/prius_hybrid --license "<licence shown on the Fuel page>"
"""

import argparse
import os
import re
import shutil
import sys

SCALE = 0.01                    # cm -> m
WHEEL_PARTS = {'Wheel_Front_Left_': 'wheel_fl', 'Wheel_Front_Right': 'wheel_fr'}
REAR_PART = 'Wheels_Rear'       # both rear wheels in one object: split by side


def parse_obj(path):
    v, vt, vn = [], [], []
    objects = {}                # name -> list of (material, [(vi, ti, ni), ...])
    order = []
    mtllib = None
    cur, mat = None, None

    def idx(tok, n):
        if not tok:
            return None
        i = int(tok)
        return i - 1 if i > 0 else n + i

    with open(path, errors='ignore') as f:
        for line in f:
            parts = line.split()
            if not parts:
                continue
            key = parts[0]
            if key == 'v':
                v.append(tuple(float(x) for x in parts[1:4]))
            elif key == 'vt':
                vt.append(tuple(float(x) for x in parts[1:3]))
            elif key == 'vn':
                vn.append(tuple(float(x) for x in parts[1:4]))
            elif key in ('o', 'g'):
                cur = line.split(maxsplit=1)[1].strip()
                if cur not in objects:
                    objects[cur] = []
                    order.append(cur)
            elif key == 'usemtl':
                mat = parts[1]
            elif key == 'mtllib':
                mtllib = line.split(maxsplit=1)[1].strip()
            elif key == 'f':
                if cur is None:
                    cur = 'default'
                    objects.setdefault(cur, [])
                    order.append(cur)
                face = []
                for tok in parts[1:]:
                    s = tok.split('/')
                    face.append((idx(s[0], len(v)),
                                 idx(s[1], len(vt)) if len(s) > 1 else None,
                                 idx(s[2], len(vn)) if len(s) > 2 else None))
                objects[cur].append((mat, face))
    return v, vt, vn, objects, order, mtllib


def bbox(points):
    return ([min(p[k] for p in points) for k in range(3)],
            [max(p[k] for p in points) for k in range(3)])


def face_points(v, faces):
    return [v[i] for _, face in faces for (i, _, _) in face]


def write_obj(path, faces, v, vt, vn, xform_p, xform_n, mtl_name, header):
    vmap, tmap, nmap = {}, {}, {}
    out_v, out_t, out_n, body = [], [], [], []
    last_mat = object()
    for mat, face in faces:
        if mat != last_mat and mat is not None:
            body.append(f'usemtl {mat}\n')
            last_mat = mat
        toks = []
        for (i, t, n) in face:
            if i not in vmap:
                vmap[i] = len(out_v) + 1
                out_v.append(xform_p(v[i]))
            tok = str(vmap[i])
            if t is not None:
                if t not in tmap:
                    tmap[t] = len(out_t) + 1
                    out_t.append(vt[t])
                tok += f'/{tmap[t]}'
            if n is not None:
                if n not in nmap:
                    nmap[n] = len(out_n) + 1
                    out_n.append(xform_n(vn[n]))
                tok += ('' if t is not None else '/') + f'/{nmap[n]}'
            toks.append(tok)
        body.append('f ' + ' '.join(toks) + '\n')
    with open(path, 'w') as f:
        f.write(header)
        f.write(f'mtllib {mtl_name}\n')
        for p in out_v:
            f.write('v {:.6f} {:.6f} {:.6f}\n'.format(*p))
        for t in out_t:
            f.write('vt {:.6f} {:.6f}\n'.format(*t))
        for n in out_n:
            f.write('vn {:.6f} {:.6f} {:.6f}\n'.format(*n))
        f.writelines(body)
    return len(out_v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('model_dir', help='Fuel model version folder (contains meshes/ and materials/)')
    ap.add_argument('out_dir', help='output folder, e.g. src/av_description/meshes/prius_hybrid')
    ap.add_argument('--license', required=True, help='licence exactly as shown on the Fuel page')
    args = ap.parse_args()

    obj_path = os.path.join(args.model_dir, 'meshes', 'Hybrid.obj')
    if not os.path.isfile(obj_path):
        sys.exit(f'not found: {obj_path}')
    v, vt, vn, objects, order, mtllib = parse_obj(obj_path)
    missing = [p for p in list(WHEEL_PARTS) + [REAR_PART, 'Hybrid'] if p not in objects]
    if missing:
        sys.exit(f'expected parts missing from OBJ: {missing}; found {order}')

    # Split the combined rear-wheel object by side (left = +x in the source frame).
    rear_l, rear_r = [], []
    for mat, face in objects[REAR_PART]:
        cx = sum(v[i][0] for (i, _, _) in face) / len(face)
        (rear_l if cx > 0 else rear_r).append((mat, face))
    wheels = {'wheel_fl': objects['Wheel_Front_Left_'], 'wheel_fr': objects['Wheel_Front_Right'],
              'wheel_rl': rear_l, 'wheel_rr': rear_r}
    body_faces = [f for name in order if name not in WHEEL_PARTS and name != REAR_PART
                  for f in objects[name]]

    # Source-frame reference points (centimetres).
    centers = {}
    ground_z = float('inf')
    for name, faces in wheels.items():
        mn, mx = bbox(face_points(v, faces))
        centers[name] = [(a + b) / 2 for a, b in zip(mn, mx)]
        ground_z = min(ground_z, mn[2])
    rear_y = (centers['wheel_rl'][1] + centers['wheel_rr'][1]) / 2

    # Source (cm; fwd=-y, left=+x, up=+z) -> base_link (m; fwd=+x, left=+y, up=+z), rear axle at origin.
    def to_base(p):
        return (SCALE * (rear_y - p[1]), SCALE * p[0], SCALE * (p[2] - ground_z))

    def rot_n(n):
        return (-n[1], n[0], n[2])

    base_centers = {k: to_base(c) for k, c in centers.items()}

    os.makedirs(args.out_dir, exist_ok=True)
    mtl_name = 'materials.mtl'
    header = ('# Derived from "Prius Hybrid" (Open Robotics, Gazebo Fuel); see ATTRIBUTION.md.\n'
              '# Modified: split into parts, converted to metres and ROS axes, re-centred.\n')

    n = write_obj(os.path.join(args.out_dir, 'body.obj'), body_faces, v, vt, vn,
                  to_base, rot_n, mtl_name, header)
    print(f'body.obj: {n} vertices')
    for name, faces in wheels.items():
        c = base_centers[name]
        n = write_obj(os.path.join(args.out_dir, f'{name}.obj'), faces, v, vt, vn,
                      lambda p, c=c: tuple(a - b for a, b in zip(to_base(p), c)),
                      rot_n, mtl_name, header)
        print(f'{name}.obj: {n} vertices, centre in base_link = '
              f'({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}) m')

    # Materials: copy, rewriting texture paths to local file names; copy the textures.
    textures = []
    src_mtl = os.path.join(os.path.dirname(obj_path), mtllib) if mtllib else None
    with open(os.path.join(args.out_dir, mtl_name), 'w') as out:
        out.write('# Derived from "Prius Hybrid" (Open Robotics, Gazebo Fuel); see ATTRIBUTION.md.\n')
        if src_mtl and os.path.isfile(src_mtl):
            for line in open(src_mtl, errors='ignore'):
                m = re.match(r'^(\s*(map_\w+|bump|disp|decal|refl)\s+)(.*\S)\s*$', line)
                if m:
                    tex = os.path.basename(m.group(3).replace('\\', '/').split()[-1])
                    textures.append(tex)
                    line = f'{m.group(1)}{tex}\n'
                out.write(line)
        else:
            print('warning: no .mtl found; meshes will render untextured')
    for tex in sorted(set(textures)):
        found = None
        for root, _, files in os.walk(args.model_dir):
            if tex in files:
                found = os.path.join(root, tex)
                break
        if found:
            shutil.copy2(found, os.path.join(args.out_dir, tex))
            print(f'texture: {tex}')
        else:
            print(f'warning: texture {tex} referenced by the .mtl was not found')

    with open(os.path.join(args.out_dir, 'ATTRIBUTION.md'), 'w') as f:
        f.write('# Vehicle visual mesh\n\n'
                '- Source: "Prius Hybrid", Gazebo Fuel, '
                'https://app.gazebosim.org/OpenRobotics/fuel/models/Prius%20Hybrid\n'
                '- Author: Ian Chen, Open Robotics (from the model\'s model.config)\n'
                f'- Licence: {args.license}\n'
                '- Modifications: split into body and four wheel meshes, converted from centimetres '
                'to metres, rotated to ROS axes (x forward, z up), re-centred on the rear axle '
                '(body) and on each wheel centre (wheels); texture paths made local.\n'
                '- Used for visualisation only. Collision geometry and vehicle parameters are this '
                'project\'s own.\n'
                '- No affiliation with or endorsement by the vehicle manufacturer is implied.\n')

    # Measured geometry (from the visual) for vehicle_params.yaml.
    fl, fr, rl, rr = (base_centers[k] for k in ('wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr'))
    bmn, bmx = bbox([to_base(p) for p in face_points(v, objects['Hybrid'])])
    side = [to_base(p) for p in face_points(v, objects['Hybrid'])]
    low = [p for p in side if 0.30 <= p[2] <= 0.85]   # door-panel band, below the mirrors
    w_mn, w_mx = bbox(face_points(v, wheels['wheel_fl']))
    print('\nMeasured from the mesh (metres):')
    print(f'  wheelbase      {(fl[0] + fr[0]) / 2:.3f}')
    print(f'  track front    {fl[1] - fr[1]:.3f}   rear {rl[1] - rr[1]:.3f}')
    print(f'  wheel radius   {SCALE * (w_mx[2] - w_mn[2]) / 2:.3f}   width {SCALE * (w_mx[0] - w_mn[0]):.3f}')
    print(f'  length         {bmx[0] - bmn[0]:.3f}   rear overhang {-bmn[0]:.3f}   '
          f'front overhang {bmx[0] - (fl[0] + fr[0]) / 2:.3f}')
    print(f'  width overall  {bmx[1] - bmn[1]:.3f}   (includes mirrors if present)')
    if low:
        lmn, lmx = bbox(low)
        print(f'  width body     {lmx[1] - lmn[1]:.3f}   (0.30-0.85 m height band)')
    print(f'  height         {bmx[2]:.3f}   lowest body point {bmn[2]:.3f}')


if __name__ == '__main__':
    main()
