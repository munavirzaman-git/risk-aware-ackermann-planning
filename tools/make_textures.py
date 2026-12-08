"""Procedural, licence-free textures for the optional Gazebo scenery (written for this project)."""
import sys
import numpy as np
from PIL import Image

out = sys.argv[1]
rng = np.random.default_rng(7)

def smooth_noise(n, scale):
    g = rng.random((n // scale + 2, n // scale + 2))
    img = Image.fromarray((g * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC)
    return np.asarray(img, dtype=float) / 255.0

# asphalt: grey base, fine aggregate grain, soft large-scale wear patches
n = 1024
base = 0.30 + 0.06 * (smooth_noise(n, 128) - 0.5) + 0.04 * (smooth_noise(n, 16) - 0.5)
grain = rng.normal(0, 0.018, (n, n))   # fine grain kept low: busy textures bloat GIFs
speck = (rng.random((n, n)) > 0.996) * rng.uniform(0.08, 0.2, (n, n))
v = np.clip(base + grain + speck, 0, 1)
rgb = np.stack([v * 0.98, v * 0.98, v * 1.02], -1)
Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8)).save(f'{out}/asphalt.png')

# concrete (kerbs, pavement): lighter, finer
c = np.clip(0.66 + 0.05 * (smooth_noise(512, 64) - 0.5) + rng.normal(0, 0.012, (512, 512)), 0, 1)
Image.fromarray((np.stack([c, c * 0.99, c * 0.96], -1) * 255).astype(np.uint8)).save(f'{out}/concrete.png')

# building facades: wall colour + grid of windows (cols x floors), frames, slight variation
def facade(name, wall, cols, floors, glass=(0.22, 0.30, 0.38)):
    W, H = 512, 512
    img = np.ones((H, W, 3)) * np.array(wall)
    img += (smooth_noise(512, 64)[..., None] - 0.5) * 0.06
    cw, fh = W / cols, H / floors
    for f in range(floors):
        for k in range(cols):
            x0, y0 = int(k * cw + 0.22 * cw), int(f * fh + 0.25 * fh)
            x1, y1 = int((k + 1) * cw - 0.22 * cw), int((f + 1) * fh - 0.2 * fh)
            shade = rng.uniform(-0.06, 0.08)
            img[y0 - 3:y1 + 3, x0 - 3:x1 + 3] = np.array(wall) * 0.75
            img[y0:y1, x0:x1] = np.clip(np.array(glass) + shade, 0, 1)
            img[y0:y0 + (y1 - y0) // 4, x0:x1] += 0.08   # sky reflection at the top
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(f'{out}/{name}.png')

facade('facade_a', (0.82, 0.78, 0.70), 6, 5)
facade('facade_b', (0.70, 0.72, 0.75), 8, 8, glass=(0.18, 0.26, 0.34))
facade('facade_c', (0.78, 0.62, 0.52), 5, 4)
print('ok')
