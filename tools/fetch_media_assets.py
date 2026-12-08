#!/usr/bin/env python3
"""Download CC0 assets for the photo-real media scenery (sim.launch.py scenery:=true media_assets:=DIR).

  python3 tools/fetch_media_assets.py [DIR]          (default ~/autonomous_vehicle_ws/media_assets)

Textures: Poly Haven (https://polyhaven.com, CC0 1.0) first, ambientCG (https://ambientcg.com, CC0 1.0) as
          fallback; 1K JPG colour, OpenGL normal and roughness maps. (On cclab ambientCG fails with an SSL
          error, Poly Haven works.)
Sky:      Poly Haven (https://polyhaven.com, CC0 1.0) HDRI, 2K .hdr, tone-mapped here and converted to an
          uncompressed DDS cubemap for Gazebo's <sky><cubemap_uri>.
Needs only the Python standard library and numpy. Writes DIR/<name>/<name>_{color,normal,roughness}.jpg
(unique file names: Gazebo caches textures by file name),
DIR/sky/sky.dds and DIR/SOURCES.md (what was downloaded from where, and its licence).
The assets are not stored in the repository; re-running is safe (existing materials are kept).
"""

import io
import json
import math
import os
import struct
import sys
import urllib.parse
import urllib.request
import zipfile

import numpy as np

UA = {'User-Agent': 'risk-aware-ackermann-planning media fetch (CC0 assets)'}

# per material: search terms for the ambientCG API, then fallback ids tried in order
MATERIALS = {
    'asphalt': (['asphalt'], ['Asphalt026C', 'Asphalt025C', 'Asphalt031', 'Asphalt012', 'Asphalt010']),
    'pavement': (['paving stones', 'concrete floor'], ['PavingStones137', 'PavingStones130', 'Concrete034']),
    'concrete': (['concrete'], ['Concrete034', 'Concrete044A', 'Concrete031']),
    'grass': (['grass'], ['Grass004', 'Grass001', 'Grass002']),
    'facade': (['facade'], ['Facade018A', 'Facade006', 'Facade001']),
}
SKIES = ['kloofendal_43d_clear', 'golden_gate_hills', 'farm_field']
# Poly Haven: keywords matched against asset id, name, tags and categories (most downloaded match first)
PH_KEYWORDS = {
    'asphalt': ['asphalt'],
    'pavement': ['paving', 'pavement', 'sidewalk', 'cobblestone'],
    'concrete': ['concrete'],
    'grass': ['grass'],
    'facade': ['facade'],          # walls only if a real facade exists (plaster looked worse than generated)
}
_PH_INDEX = None


def ph_candidates(name):
    global _PH_INDEX
    if _PH_INDEX is None:
        try:
            _PH_INDEX = json.loads(get('https://api.polyhaven.com/assets?t=textures'))
        except Exception as e:  # noqa: BLE001
            print(f'    (Poly Haven texture list failed: {e})')
            _PH_INDEX = {}
    hits = []
    for aid, a in _PH_INDEX.items():
        text = ' '.join([aid, a.get('name', '')] + a.get('tags', []) + a.get('categories', [])).lower()
        if any(k in text for k in PH_KEYWORDS[name]):
            # name/id match beats a tag-only match
            direct = any(k.replace(' ', '_') in aid or k in a.get('name', '').lower() for k in PH_KEYWORDS[name])
            hits.append((direct, a.get('download_count', 0), aid))
    return [aid for _, _, aid in sorted(hits, reverse=True)[:6]]


def ph_download(asset_id, out):
    files = json.loads(get(f'https://api.polyhaven.com/files/{asset_id}'))
    want = {'color': ['Diffuse', 'diff'], 'normal': ['nor_gl'], 'roughness': ['Rough', 'rough']}
    found = {}
    for k, keys in want.items():
        for key in keys:
            try:
                found[k] = get(files[key]['1k']['jpg']['url'], 120)
                break
            except (KeyError, TypeError):
                continue
    if 'color' not in found:
        raise RuntimeError('no 1k colour map')
    os.makedirs(out, exist_ok=True)
    for k, b in found.items():
        with open(os.path.join(out, f'{os.path.basename(out)}_{k}.jpg'), 'wb') as f:
            f.write(b)
    return sorted(found)


def get(url, timeout=60):
    with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=timeout) as r:
        return r.read()


def acg_search(term):
    """Material ids from the ambientCG API (best effort; the fallbacks cover an API change)."""
    try:
        q = urllib.parse.quote(term)
        data = json.loads(get(f'https://ambientcg.com/api/v2/full_json?type=Material&q={q}&sort=Popular&limit=8'))
        return [a['assetId'] for a in data.get('foundAssets', []) if 'assetId' in a]
    except Exception as e:  # noqa: BLE001
        print(f'    (ambientCG search "{term}" failed: {e})')
        return []


def acg_download(asset_id, out):
    z = zipfile.ZipFile(io.BytesIO(get(f'https://ambientcg.com/get?file={asset_id}_1K-JPG.zip', 120)))
    want = {'color': '_Color.jpg', 'normal': '_NormalGL.jpg', 'roughness': '_Roughness.jpg'}
    found = {}
    for k, suffix in want.items():
        names = [n for n in z.namelist() if n.endswith(suffix)]
        if names:
            found[k] = z.read(names[0])
    if 'color' not in found:
        raise RuntimeError('no colour map in zip')
    os.makedirs(out, exist_ok=True)
    for k, b in found.items():
        with open(os.path.join(out, f'{os.path.basename(out)}_{k}.jpg'), 'wb') as f:
            f.write(b)
    return sorted(found)

# ------------------------------------------------------------------------------------------ sky


def read_hdr(b):
    """Radiance RGBE (.hdr), new-style RLE scanlines -> float32 HxWx3."""
    i = b.index(b'\n\n') + 2
    j = b.index(b'\n', i)
    dims = b[i:j].split()
    h, w = int(dims[1]), int(dims[3])
    p = j + 1
    img = np.zeros((h, w, 4), np.uint8)
    for y in range(h):
        if b[p] != 2 or b[p + 1] != 2:
            raise RuntimeError('unsupported .hdr (not RLE)')
        p += 4
        for c in range(4):
            x = 0
            while x < w:
                n = b[p]
                p += 1
                if n > 128:
                    n -= 128
                    img[y, x:x + n, c] = b[p]
                    p += 1
                else:
                    img[y, x:x + n, c] = np.frombuffer(b, np.uint8, n, p)
                    p += n
                x += n
    e = img[..., 3].astype(np.int32)
    scale = np.where(e > 0, np.ldexp(1.0, e - 136), 0.0)
    return img[..., :3].astype(np.float32) * scale[..., None]


def tonemap(rgb, exposure):
    """Reinhard on luminance (keeps the sky's colour; per-channel Reinhard washed it out to grey-white)."""
    lum = 0.2126 * rgb[..., 0] + 0.7152 * rgb[..., 1] + 0.0722 * rgb[..., 2]
    lx = lum * exposure
    scale = np.where(lum > 0, (lx / (1.0 + lx)) / np.maximum(lum, 1e-9), 0.0)
    x = np.clip(rgb * scale[..., None], 0, 1)
    return np.clip(x ** (1 / 2.2) * 255.0, 0, 255).astype(np.uint8)


def cube_faces(eq, size):
    """Equirectangular (z-up panorama) -> 6 faces in DDS order +X,-X,+Y,-Y,+Z,-Z (y-up cube space)."""
    h, w, _ = eq.shape
    t = (np.arange(size) + 0.5) / size * 2 - 1
    u, v = np.meshgrid(t, t)                 # u: columns left->right, v: rows top->bottom
    one = np.ones_like(u)
    dirs = [(one, -v, -u), (-one, -v, u), (u, one, v), (u, -one, -v), (u, -v, one), (-u, -v, -one)]
    faces = []
    for x, y, z in dirs:
        lon = np.arctan2(x, -z)              # panorama centre looks along -z
        lat = np.arctan2(y, np.hypot(x, z))
        px = ((lon / (2 * np.pi) + 0.5) * w).astype(int) % w
        py = np.clip(((0.5 - lat / np.pi) * h).astype(int), 0, h - 1)
        faces.append(eq[py, px])
    return faces


def write_dds_cube(path, faces):
    size = faces[0].shape[0]
    hdr = struct.pack('<4sIIIIIII11I', b'DDS ', 124, 0x1 | 0x2 | 0x4 | 0x8 | 0x1000, size, size, size * 4,
                      0, 1, *([0] * 11))
    pf = struct.pack('<IIIIIIII', 32, 0x41, 0, 32, 0x00FF0000, 0x0000FF00, 0x000000FF, 0xFF000000)
    caps = struct.pack('<IIIII', 0x1000 | 0x8, 0x200 | 0xFC00, 0, 0, 0)
    with open(path, 'wb') as f:
        f.write(hdr + pf + caps)
        for face in faces:
            bgra = np.dstack([face[..., 2], face[..., 1], face[..., 0], np.full(face.shape[:2], 255, np.uint8)])
            f.write(bgra.astype(np.uint8).tobytes())


def write_png(path, rgb):
    import zlib
    h, w, _ = rgb.shape
    raw = b''.join(b'\x00' + rgb[y].tobytes() for y in range(h))

    def chunk(t, d):
        return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def fetch_sky(out):
    for name in SKIES:
        try:
            files = json.loads(get(f'https://api.polyhaven.com/files/{name}'))
            url = files['hdri']['2k']['hdr']['url']
            print(f'  sky: {name} ({url})')
            eq = read_hdr(get(url, 300))
            # exposure from the SKY (upper half): its median luminance -> 0.45 before Reinhard. The first
            # version used the whole panorama's median (half ground), so the sky came out nearly white.
            up = eq[: eq.shape[0] // 2]
            lum_up = 0.2126 * up[..., 0] + 0.7152 * up[..., 1] + 0.0722 * up[..., 2]
            exposure = 0.45 / max(1e-6, float(np.median(lum_up)))
            eq8 = tonemap(eq, exposure)
            os.makedirs(out, exist_ok=True)
            write_dds_cube(os.path.join(out, 'sky.dds'), cube_faces(eq8, 512))
            # panorama for the sky dome (photo.py): Gazebo's <sky> cubemap did not show in the cameras
            write_png(os.path.join(out, 'sky_pano.png'), eq8)
            # preview strip of the six faces (binary PPM, no image library needed)
            strip = np.concatenate(cube_faces(eq8, 128), axis=1)
            with open(os.path.join(out, 'faces_preview.ppm'), 'wb') as f:
                f.write(b'P6 %d %d 255\n' % (strip.shape[1], strip.shape[0]) + strip.tobytes())
            return name, f'https://polyhaven.com/a/{name}'
        except Exception as e:  # noqa: BLE001
            print(f'  sky {name} failed: {e}')
    return None, None


def main():
    root = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else
                           os.path.expanduser('~/autonomous_vehicle_ws/media_assets'))
    os.makedirs(root, exist_ok=True)
    print(f'=== media assets -> {root}')
    sources = ['# Media assets (CC0 1.0, downloaded by tools/fetch_media_assets.py)', '']
    for name, (terms, fallback) in MATERIALS.items():
        out = os.path.join(root, name)
        for k in ('color', 'normal', 'roughness'):      # earlier version wrote color.jpg etc.: rename
            old, new = os.path.join(out, f'{k}.jpg'), os.path.join(out, f'{name}_{k}.jpg')
            if os.path.isfile(old) and not os.path.isfile(new):
                os.rename(old, new)
        if os.path.isfile(os.path.join(out, f'{name}_color.jpg')) and os.path.isfile(os.path.join(out, 'SOURCE')):
            src = open(os.path.join(out, 'SOURCE')).read().strip()
            print(f'  {name}: kept ({src})')
            sources.append(f'- {name}: {src}')
            continue
        done = False
        for asset_id in ph_candidates(name):
            try:
                maps = ph_download(asset_id, out)
                src = f'Poly Haven {asset_id}, https://polyhaven.com/a/{asset_id}, CC0 1.0 ({", ".join(maps)})'
                done = True
                break
            except Exception as e:  # noqa: BLE001
                print(f'    {name}: Poly Haven {asset_id} failed: {e}')
        if not done:
            cands = []
            for t in terms:
                cands += [c for c in acg_search(t) if c not in cands]
            cands += [c for c in fallback if c not in cands]
            for asset_id in cands:
                try:
                    maps = acg_download(asset_id, out)
                    src = f'ambientCG {asset_id}, https://ambientcg.com/view?id={asset_id}, CC0 1.0 ({", ".join(maps)})'
                    done = True
                    break
                except Exception as e:  # noqa: BLE001
                    print(f'    {name}: ambientCG {asset_id} failed: {e}')
                    if 'SSL' in str(e):
                        print(f'    {name}: ambientCG unreachable from here; skipping its other candidates')
                        break
        if done:
            open(os.path.join(out, 'SOURCE'), 'w').write(src + '\n')
            print(f'  {name}: {src}')
            sources.append(f'- {name}: {src}')
        else:
            print(f'  {name}: NOT DOWNLOADED (the procedural texture is used instead)')
    sky_out = os.path.join(root, 'sky')
    if os.environ.get('AV_MEDIA_SKY') != '1':
        # the photo sky never showed in Gazebo's sensor cameras (cubemap and dome tried); not fetched by default
        src = ''
    elif os.path.isfile(os.path.join(sky_out, 'sky_pano.png')) and os.path.isfile(os.path.join(sky_out, 'SOURCE')):
        src = open(os.path.join(sky_out, 'SOURCE')).read().strip()
        print(f'  sky: kept ({src})')
    else:
        name, url = fetch_sky(sky_out)
        src = f'Poly Haven {name}, {url}, CC0 1.0 (2K .hdr, tone-mapped, 512 px DDS cubemap)' if name else ''
        if src:
            open(os.path.join(sky_out, 'SOURCE'), 'w').write(src + '\n')
        else:
            print('  sky: NOT DOWNLOADED (plain background colour is used)')
    if src:
        sources.append(f'- sky: {src}')
    open(os.path.join(root, 'SOURCES.md'), 'w').write('\n'.join(sources) + '\n')
    print(f'=== wrote {os.path.join(root, "SOURCES.md")}')


if __name__ == '__main__':
    main()
