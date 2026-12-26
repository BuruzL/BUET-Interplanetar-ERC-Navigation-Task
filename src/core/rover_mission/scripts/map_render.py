#!/usr/bin/env python3
"""Presentation renders of a site-prep run: hero stills and an orbit video.

    ros2 run rover_mission map_render.py [RUN_DIR] [--video] [--seconds 14] [--fps 30]
    (no RUN_DIR: the newest ~/rover_maps/**/site_prep_* folder)

Reads dense_map.pcd (coloured, start-area frame), trajectory.tum and cubes.csv
from the run folder and writes into <run>/report/:
    render_hero.png      oblique 3-D view of the whole site, path and cubes
    render_top.png       straight down, the map as a plan
    render_low.png       low, raking view across the terrain
    render_orbit.mp4     (--video) a slow orbit around the site

A small software point renderer, not matplotlib: points are projected with a
pinhole camera, z-buffered (nearer points win), splatted to 2x2 px, and shaded
with eye-dome lighting (EDL, as in CloudCompare / Potree), which darkens
depth discontinuities so relief and edges read without any surface normals.
"""
import argparse
import csv
import glob
import math
import os
import subprocess
import sys

if os.environ.get('PYTHONNOUSERSITE') != '1':
    # a pip NumPy 2.x in ~/.local breaks the system SciPy/PIL; use the system ones
    os.environ['PYTHONNOUSERSITE'] = '1'
    os.execv(sys.executable, [sys.executable] + sys.argv)

import numpy as np                                     # noqa: E402
from PIL import Image, ImageDraw, ImageFont            # noqa: E402

CUBE_RGB = {'red': (229, 57, 53), 'green': (67, 160, 71), 'blue': (30, 136, 229),
            'white': (245, 245, 245)}


def read_pcd(path):
    with open(path, 'rb') as f:
        hdr = {}
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            if not line or line.startswith('#'):
                continue
            k, *v = line.split()
            hdr[k.upper()] = v
            if k.upper() == 'DATA':
                break
        n = int(hdr['POINTS'][0])
        dt = np.dtype([(fn, 'f4') for fn in hdr['FIELDS']])
        a = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
    xyz = np.stack([a['x'], a['y'], a['z']], 1).astype(np.float32)
    u = a['rgb'].view(np.uint32)
    rgb = np.stack([(u >> 16) & 255, (u >> 8) & 255, u & 255], 1).astype(np.uint8)
    ok = np.isfinite(xyz).all(1)
    return xyz[ok], rgb[ok]


def start_transform(run):
    p = os.path.join(run, 'start_area.yaml')
    sx = sy = syaw = 0.0
    if os.path.exists(p):
        import re
        t = open(p).read()
        m = re.search(r'x:\s*([-\d.e]+),\s*y:\s*([-\d.e]+),\s*yaw_deg:\s*([-\d.e]+)', t)
        if m:
            sx, sy, syaw = map(float, m.groups())
    c, s = math.cos(math.radians(syaw)), math.sin(math.radians(syaw))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.array([sx, sy, 0.0])


def look_at(eye, target, up=(0, 0, 1)):
    f = np.asarray(target, float) - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return np.stack([r, -u, f])          # rows: camera x (right), y (down), z (forward)


class Renderer:
    def __init__(self, xyz, rgb, w, h, fov_deg=45.0):
        self.xyz, self.rgb = xyz, rgb.astype(np.float32)
        self.w, self.h = w, h
        self.f = 0.5 * w / math.tan(math.radians(fov_deg) / 2)

    def project(self, P, eye, R):
        c = (P - eye) @ R.T
        z = c[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.f * c[:, 0] / z + self.w / 2
            v = self.f * c[:, 1] / z + self.h / 2
        return u, v, z

    def render(self, eye, target, sky_top=(18, 22, 30), sky_bot=(52, 58, 70), edl=0.55):
        eye = np.asarray(eye, float)
        R = look_at(eye, target)
        u, v, z = self.project(self.xyz, eye, R)
        ok = (z > 0.3) & (u >= 0) & (u < self.w - 1) & (v >= 0) & (v < self.h - 1)
        u, v, z, col = u[ok].astype(np.int32), v[ok].astype(np.int32), z[ok], self.rgb[ok]
        W, H = self.w, self.h
        depth = np.full(W * H, np.inf, np.float32)
        img = np.zeros((W * H, 3), np.float32)
        order = np.argsort(-z)                         # far first, near overwrites
        # splat size by distance: 2x2 near, 1x1 far
        for du, dv in ((0, 0), (1, 0), (0, 1), (1, 1)):
            idx = ((v + dv) * W + (u + du))[order]
            img[idx] = col[order]
            depth[idx] = z[order]
        depth = depth.reshape(H, W)
        img = img.reshape(H, W, 3)
        have = np.isfinite(depth)
        # fill 1-px pinholes from neighbours (max-depth gaps between splats)
        from scipy import ndimage
        if have.any():
            dist, (jy, jx) = ndimage.distance_transform_edt(~have, return_indices=True)
            hole = (~have) & (dist <= 1.5)
            img[hole] = img[jy[hole], jx[hole]]
            depth[hole] = depth[jy[hole], jx[hole]]
            have |= hole
        # eye-dome lighting
        if edl > 0 and have.any():
            ld = np.where(have, np.log2(np.maximum(depth, 1e-3)), np.nan)
            ref = np.nanmax(ld)
            ld = np.where(have, ld, ref + 4.0)         # background counts as far
            resp = np.zeros_like(ld)
            for rr in (1, 2):
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    nb = np.roll(np.roll(ld, dy * rr, 0), dx * rr, 1)
                    resp += np.maximum(0.0, ld - nb) / rr
            shade = np.exp(-resp * 300.0 * edl / 8.0)
            img *= shade[..., None]
        # background: vertical gradient
        t = np.linspace(0, 1, H)[:, None, None]
        sky = (np.array(sky_top) * (1 - t) + np.array(sky_bot) * t) * np.ones((1, W, 1))
        out = np.where(have[..., None], img, sky)
        return np.clip(out, 0, 255).astype(np.uint8), eye, R, depth

    def overlay(self, im, eye, R, depth, path=None, cubes=(), title=None, sub=None):
        pil = Image.fromarray(im)
        d = ImageDraw.Draw(pil, 'RGBA')
        try:
            font = ImageFont.truetype('DejaVuSans-Bold.ttf', max(14, self.h // 45))
            small = ImageFont.truetype('DejaVuSans.ttf', max(12, self.h // 60))
        except OSError:
            font = small = ImageFont.load_default()
        if path is not None and len(path) > 1:
            u, v, z = self.project(path, eye, R)
            pts = [(float(a), float(b)) for a, b, c in zip(u, v, z) if c > 0.3]
            if len(pts) > 1:
                d.line(pts, fill=(255, 213, 79, 165), width=max(2, self.h // 540))
        for c in cubes:
            p = np.array([[c['x'], c['y'], c['z'] + 0.05]])
            u, v, z = self.project(p, eye, R)
            if z[0] <= 0.3 or not (0 <= u[0] < self.w and 0 <= v[0] < self.h):
                continue
            r = max(7, int(self.f * 0.30 / z[0]))      # 30 cm circle = the 5-point radius
            col = CUBE_RGB.get(c['colour'], (255, 255, 255))
            d.ellipse([u[0] - r, v[0] - r, u[0] + r, v[0] + r], outline=col + (255,), width=3)
            label = f"{c['colour']} ({c['x']:.2f}, {c['y']:.2f})"
            lx, ly = u[0] + r + 6, v[0] - r - 6
            tb = d.textbbox((lx, ly), label, font=small)
            if tb[2] > self.w - 8:                       # flip left of the marker
                lx = u[0] - r - 6 - (tb[2] - tb[0])
                tb = d.textbbox((lx, ly), label, font=small)
            d.rectangle([tb[0] - 4, tb[1] - 3, tb[2] + 4, tb[3] + 3], fill=(0, 0, 0, 150))
            d.text((lx, ly), label, fill=col + (255,), font=small)
        if title:
            d.text((24, 18), title, fill=(255, 255, 255, 235), font=font)
        if sub:
            d.text((24, 18 + int(font.size * 1.4)), sub, fill=(200, 205, 215, 220), font=small)
        return pil


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run', nargs='?')
    ap.add_argument('--video', action='store_true')
    ap.add_argument('--seconds', type=float, default=14.0)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--title', default='ARCh Site Preparation - 3-D site map')
    a = ap.parse_args()
    run = a.run
    if run is None:
        runs = sorted(glob.glob(os.path.expanduser('~/rover_maps/**/site_prep_*'), recursive=True),
                      key=os.path.getmtime)
        run = runs[-1]
    run = os.path.expanduser(run)
    out = os.path.join(run, 'report')
    os.makedirs(out, exist_ok=True)
    xyz, rgb = read_pcd(os.path.join(run, 'dense_map.pcd'))
    R0, t0 = start_transform(run)
    path = None
    tp = os.path.join(run, 'trajectory.tum')
    if os.path.exists(tp):
        tt = np.loadtxt(tp, ndmin=2)
        if len(tt):
            path = tt[:, 1:4] @ R0.T + t0
            path[:, 2] += 0.05
    cubes = []
    cp = os.path.join(run, 'cubes.csv')
    if os.path.exists(cp):
        for row in csv.DictReader(open(cp)):
            if row.get('x_m'):
                cubes.append(dict(colour=row['colour'], x=float(row['x_m']),
                                  y=float(row['y_m']), z=float(row['z_m'])))
    lo, hi = np.percentile(xyz, [1, 99], axis=0)
    cen = (lo + hi) / 2
    cen[2] = float(np.percentile(xyz[:, 2], 30))
    span = float(max(hi[0] - lo[0], hi[1] - lo[1]))
    n = len(xyz)
    sub = f'{n / 1e6:.2f} M points  ·  2.5 cm voxels  ·  Livox Mid-360 + ZED 2i  ·  start-area frame'
    print(f'{run}: {n} points, site {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} m')

    big = Renderer(xyz, rgb, 1920, 1080, fov_deg=42)
    views = {
        'render_hero': ((cen[0] - 0.78 * span, cen[1] - 1.05 * span, cen[2] + 0.80 * span), cen,
                        a.title),
        'render_top': ((cen[0], cen[1] - 0.001, cen[2] + 1.25 * span), cen,
                       'Plan view - coloured lidar map'),
        'render_low': ((cen[0] - 0.80 * span, cen[1] - 0.15 * span, cen[2] + 0.16 * span),
                       (cen[0] + 0.1 * span, cen[1], cen[2]),
                       'Low-angle view - terrain relief and obstacles'),
    }
    for name, (eye, tgt, title) in views.items():
        im, e, R, dep = big.render(eye, tgt)
        big.overlay(im, e, R, dep, path, cubes, title, sub).save(os.path.join(out, f'{name}.png'))
        print(f'  {name}.png')

    if a.video:
        vid = Renderer(xyz, rgb, 1280, 720, fov_deg=45)
        frames = int(a.seconds * a.fps)
        tmp = os.path.join(out, '_frames')
        os.makedirs(tmp, exist_ok=True)
        rad = 1.15 * span
        for k in range(frames):
            s = k / frames
            ang = math.radians(-120) + 2 * math.pi * s
            height = 0.55 * span + 0.12 * span * math.sin(2 * math.pi * s)
            eye = (cen[0] + rad * math.cos(ang), cen[1] + rad * math.sin(ang), cen[2] + height)
            im, e, R, dep = vid.render(eye, cen)
            vid.overlay(im, e, R, dep, path, cubes, a.title, sub
                        ).save(os.path.join(tmp, f'{k:04d}.png'))
            if k % 60 == 0:
                print(f'  frame {k}/{frames}', flush=True)
        mp4 = os.path.join(out, 'render_orbit.mp4')
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(a.fps),
                        '-i', os.path.join(tmp, '%04d.png'), '-c:v', 'libx264', '-crf', '22',
                        '-preset', 'slow', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', mp4],
                       check=True)
        for f in os.listdir(tmp):
            os.remove(os.path.join(tmp, f))
        os.rmdir(tmp)
        print(f'  render_orbit.mp4 ({os.path.getsize(mp4) / 1e6:.1f} MB)')


if __name__ == '__main__':
    main()
