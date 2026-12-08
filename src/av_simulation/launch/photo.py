"""Photo-real materials and sky for the optional media scenery (sim.launch.py scenery:=true media_assets:=DIR).

VISUAL ONLY, like scenery.py. DIR is filled by tools/fetch_media_assets.py with CC0 assets (ambientCG
textures, a Poly Haven sky converted to a cubemap); the assets are downloaded, not stored in the repository.
Each material is used only if its files exist, so a partial download still works and an empty DIR gives the
procedural scenery.

Box visuals map a texture once per face, which stretches photographs; surfaces that need a repeating texture
(road, pavement, grass, parking lot, building walls) are written here as OBJ meshes with UVs in metres.
"""

import math
import os
import tempfile

MAPS = ('color', 'normal', 'roughness')


class Assets:
    def __init__(self, root):
        self.root = root if root and os.path.isdir(root) else None

    # file names carry the material name: Gazebo's renderer caches textures by file NAME, so five
    # different 'color.jpg' files all rendered as the first one loaded (everything looked like asphalt)
    def map_path(self, name, kind):
        return os.path.join(self.root, name, f'{name}_{kind}.jpg')

    def has(self, name):
        return bool(self.root) and os.path.isfile(self.map_path(name, 'color'))

    def source(self, name):
        try:
            with open(os.path.join(self.root, name, 'SOURCE')) as f:
                return f.read()
        except OSError:
            return ''

    def sky(self):
        p = os.path.join(self.root, 'sky', 'sky.dds') if self.root else ''
        return p if p and os.path.isfile(p) else None

    def material(self, name, tint='1 1 1', normal=True):
        nm = self.map_path(name, 'normal')
        rm = self.map_path(name, 'roughness')
        maps = f'<albedo_map>{self.map_path(name, "color")}</albedo_map>'
        if normal and os.path.isfile(nm) and os.environ.get('AV_MEDIA_NORMAL_MAPS', '1') == '1':
            maps += f'<normal_map>{nm}</normal_map>'
        maps += f'<roughness_map>{rm}</roughness_map>' if os.path.isfile(rm) else '<roughness>0.9</roughness>'
        return (f'<material><ambient>{tint} 1</ambient><diffuse>{tint} 1</diffuse>'
                f'<specular>0.1 0.1 0.1 1</specular>'
                f'<pbr><metal>{maps}<metalness>0</metalness></metal></pbr></material>')


def apply_sky(sdf, assets):
    """No-op, kept for the call sites. Two attempts at a photo sky did not show in the sensor cameras
    (2026-12-08): <sky><cubemap_uri> with a DDS cubemap, and an emissive textured dome (sky_dome, unused).
    The sky stays the plain background colour."""
    return sdf


def sky_dome(name, assets, cx, cy, radius=1000.0):
    """Hemisphere (from 6 deg below the horizon) of the tone-mapped panorama, seen from inside, emissive so
    the sun does not shade it. Needs the media cameras' far clip beyond radius + distance to the centre."""
    pano = os.path.join(assets.root, 'sky', 'sky_pano.png') if assets and assets.root else ''
    if not pano or not os.path.isfile(pano):
        return ''
    o, nu, nv = Obj(), 72, 24
    lat0 = math.radians(-6.0)
    for i in range(nv):
        la0 = lat0 + (math.pi / 2 - lat0) * i / nv
        la1 = lat0 + (math.pi / 2 - lat0) * (i + 1) / nv
        for j in range(nu):
            p0, p1 = 2 * math.pi * (j / nu - 0.5), 2 * math.pi * ((j + 1) / nu - 0.5)

            def P(phi, lat):
                return (cx + radius * math.cos(lat) * math.cos(phi), cy + radius * math.cos(lat) * math.sin(phi),
                        radius * math.sin(lat))

            def UV(frac, lat):
                return (frac, 0.5 + lat / math.pi)      # OBJ convention: v = 0 at the image bottom
            pm, lm = 0.5 * (p0 + p1), 0.5 * (la0 + la1)
            inward = (-math.cos(lm) * math.cos(pm), -math.cos(lm) * math.sin(pm), -math.sin(lm))
            # counter-clockwise seen from inside
            o.quad([P(p0, la0), P(p0, la1), P(p1, la1), P(p1, la0)],
                   [UV(j / nu, la0), UV(j / nu, la1), UV((j + 1) / nu, la1), UV((j + 1) / nu, la0)], inward)
    path = o.write(name)
    mat = ('<material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse><specular>0 0 0 1</specular>'
           f'<emissive>1 1 1 1</emissive><pbr><metal><albedo_map>{pano}</albedo_map>'
           f'<emissive_map>{pano}</emissive_map><roughness>1</roughness><metalness>0</metalness></metal></pbr>'
           '</material>')
    return mesh_visual('sky_dome', path, mat, cast_shadows=False)

# ------------------------------------------------------------------------------------------ meshes


def _mesh_dir():
    d = os.path.join(tempfile.gettempdir(), 'av_media_meshes')
    os.makedirs(d, exist_ok=True)
    return d


class Obj:
    """Minimal OBJ writer: vertices with UV and normal, triangles."""

    def __init__(self):
        self.v, self.t, self.n, self.f = [], [], [], []

    def quad(self, p, uv, nrm):
        """p: 4 corners counter-clockwise seen from the normal side; uv: 4 (u, v); nrm: (nx, ny, nz)."""
        base = len(self.v)
        self.v += p
        self.t += uv
        self.n += [nrm] * 4
        a, b, c, d = (base + 1, base + 2, base + 3, base + 4)
        self.f += [(a, b, c), (a, c, d)]

    def write(self, name):
        path = os.path.join(_mesh_dir(), name + '.obj')
        with open(path, 'w') as f:
            f.write('# generated by av_simulation/launch/photo.py (visual only)\n')
            f.writelines(f'v {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in self.v)
            f.writelines(f'vt {u:.4f} {v:.4f}\n' for u, v in self.t)
            f.writelines(f'vn {a:.4f} {b:.4f} {c:.4f}\n' for a, b, c in self.n)
            f.writelines(f'f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n' for a, b, c in self.f)
        return path


def mesh_visual(name, path, material, z=0.0, cast_shadows=True):
    return (f'<visual name="{name}"><pose>0 0 {z} 0 0 0</pose>'
            f'<geometry><mesh><uri>file://{path}</uri></mesh></geometry>{material}'
            f'<cast_shadows>{"true" if cast_shadows else "false"}</cast_shadows></visual>')


def _frames(xs, ys, step=2.0):
    """Resample a polyline every ~step m: (x, y, nx, ny, s), n = left normal."""
    out, s, last = [], 0.0, None
    for i in range(len(xs)):
        if last is not None:
            s += math.hypot(xs[i] - xs[last], ys[i] - ys[last])
        if last is None or i == len(xs) - 1 or s - (out[-1][4] if out else 0.0) >= step:
            a, b = max(0, i - 1), min(len(xs) - 1, i + 1)
            th = math.atan2(ys[b] - ys[a], xs[b] - xs[a])
            out.append((xs[i], ys[i], -math.sin(th), math.cos(th), s))
        last = i
    return out


def road_strip(name, xs, ys, d_lo, d_hi, z, tile):
    """Flat strip between lateral offsets d_lo < d_hi along the road, top at z; texture repeats every tile m."""
    o, fr = Obj(), _frames(xs, ys)
    for (x0, y0, nx0, ny0, s0), (x1, y1, nx1, ny1, s1) in zip(fr, fr[1:]):
        p = [(x0 + nx0 * d_lo, y0 + ny0 * d_lo, z), (x1 + nx1 * d_lo, y1 + ny1 * d_lo, z),
             (x1 + nx1 * d_hi, y1 + ny1 * d_hi, z), (x0 + nx0 * d_hi, y0 + ny0 * d_hi, z)]
        uv = [(s0 / tile, d_lo / tile), (s1 / tile, d_lo / tile), (s1 / tile, d_hi / tile), (s0 / tile, d_hi / tile)]
        o.quad(p, uv, (0, 0, 1))
    return o.write(name)


def kerbed_strip(name, xs, ys, d_in, d_out, height, tile):
    """Raised strip (pavement): top face plus the vertical face toward the road (d_in side)."""
    o, fr = Obj(), _frames(xs, ys)
    lo, hi = min(d_in, d_out), max(d_in, d_out)
    side = 1.0 if d_in < d_out else -1.0           # road lies on the -side direction from d_in
    for (x0, y0, nx0, ny0, s0), (x1, y1, nx1, ny1, s1) in zip(fr, fr[1:]):
        p = [(x0 + nx0 * lo, y0 + ny0 * lo, height), (x1 + nx1 * lo, y1 + ny1 * lo, height),
             (x1 + nx1 * hi, y1 + ny1 * hi, height), (x0 + nx0 * hi, y0 + ny0 * hi, height)]
        o.quad(p, [(s0 / tile, lo / tile), (s1 / tile, lo / tile), (s1 / tile, hi / tile), (s0 / tile, hi / tile)],
               (0, 0, 1))
        a0 = (x0 + nx0 * d_in, y0 + ny0 * d_in)
        a1 = (x1 + nx1 * d_in, y1 + ny1 * d_in)
        nrm = (-side * nx0, -side * ny0, 0.0)
        q = [(a0[0], a0[1], 0.0), (a1[0], a1[1], 0.0), (a1[0], a1[1], height), (a0[0], a0[1], height)]
        if side < 0:
            q = [q[1], q[0], q[3], q[2]]
        o.quad(q, [(s0 / tile, 0), (s1 / tile, 0), (s1 / tile, height / tile), (s0 / tile, height / tile)], nrm)
    return o.write(name)


def ground_quad(name, cx, cy, w, h, z, tile):
    o = Obj()
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    o.quad([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)],
           [(x0 / tile, y0 / tile), (x1 / tile, y0 / tile), (x1 / tile, y1 / tile), (x0 / tile, y1 / tile)], (0, 0, 1))
    return o.write(name)


def building_walls(name, x, y, yaw, w, d, h, tile_w, tile_h):
    """Four walls of a w x d x h building (no roof), facade texture repeating every tile_w x tile_h m."""
    o = Obj()
    c, s = math.cos(yaw), math.sin(yaw)

    def P(a, b, z):
        return (x + c * a - s * b, y + s * a + c * b, z)
    corners = [(w / 2, -d / 2), (w / 2, d / 2), (-w / 2, d / 2), (-w / 2, -d / 2)]
    for k in range(4):
        (a0, b0), (a1, b1) = corners[k], corners[(k + 1) % 4]
        length = math.hypot(a1 - a0, b1 - b0)
        ex, ey = (b1 - b0) / length, -(a1 - a0) / length       # outward normal in the building frame
        nrm = (c * ex - s * ey, s * ex + c * ey, 0.0)
        u1 = max(1.0, round(length / tile_w))                   # whole facade tiles per wall
        v1 = max(1.0, round(h / tile_h))
        o.quad([P(a0, b0, 0), P(a1, b1, 0), P(a1, b1, h), P(a0, b0, h)],
               [(0, v1), (u1, v1), (u1, 0), (0, 0)], nrm)
    return o.write(name)
