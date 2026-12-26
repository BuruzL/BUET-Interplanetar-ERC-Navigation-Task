#!/usr/bin/env python3
"""Turn a Site Preparation mapping run into presentation-ready map products.

    ros2 run arch_missions map_report.py [RUN_DIR] [--truth cubes.yaml] [--arena X0 X1 Y0 Y1]
    (no RUN_DIR: the newest ~/rover_maps/site_prep_* folder)

Reads what site_prep_mapping.launch.py saved in the run folder
    dense_map.pcd     every lidar point on the loop-closed path, ZED colour (dense_map.py)
    dense_map.json    how it was built: voxel, loop-closure corrections, colour share
    map.pcd           SC-PGO's own map (fallback when there is no dense map)
    trajectory.tum    the rover's path (SC-PGO, map frame)
    cubes.csv         cube estimates (cube_detector.py)
    start_area.yaml   the rover's start pose in the briefing's start-area frame
and writes <run>/report/
    1_orthophoto.png  true-colour top view (dense map), 1 m grid, path, cubes, scale bar
    2_elevation.png   hill-shaded height map with 10 cm contours
    3_hazards.png     traversability: slope and step-height classes
    4_coverage.png    point density per m², holes inside the explored area
    5_3d_view.png     oblique 3-D view of the coloured map
    elevation.npz     the gridded terrain (ground, top, density) for further analysis
    summary.md        frame, cube table, products and their purpose, and numbers for
                      every rule 11.7.7.3 criterion: coverage, completeness,
                      resolution, accuracy - slide text

--truth  a cubes YAML ({cubes: {red: {x, y, z}, ...}}, start-area frame) adds the
         error and the rule 11.7.4 points per cube (simulation ground truth).
--arena  the arena rectangle in the start-area frame (from the briefing): adds the
         share of the arena that was mapped.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

if os.environ.get('PYTHONNOUSERSITE') != '1':
    # A pip NumPy 2.x in ~/.local breaks the system matplotlib; use the system one.
    try:
        import matplotlib  # noqa: F401
        import matplotlib.pyplot  # noqa: F401
    except Exception:  # noqa: BLE001
        os.environ['PYTHONNOUSERSITE'] = '1'
        os.execv(sys.executable, [sys.executable] + sys.argv)

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.colors import LightSource, ListedColormap, LogNorm  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402
from mpl_toolkits.axes_grid1.anchored_artists import AnchoredSizeBar  # noqa: E402

try:
    from scipy import ndimage
except ImportError:          # report still works, without hole filling / completeness
    ndimage = None

CUBE_COLOURS = {'red': '#e53935', 'green': '#43a047', 'blue': '#1e88e5', 'white': '#fafafa'}


# ---------------------------------------------------------------- inputs
def read_pcd(path):
    """Minimal PCD reader (binary / ascii): returns xyz (N,3) and rgb (N,3) or None."""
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
        fields, sizes, types = hdr['FIELDS'], list(map(int, hdr['SIZE'])), hdr['TYPE']
        counts = list(map(int, hdr.get('COUNT', ['1'] * len(fields))))
        n = int(hdr['POINTS'][0])
        fmt = {('F', 4): 'f4', ('F', 8): 'f8', ('U', 4): 'u4', ('U', 1): 'u1', ('I', 4): 'i4',
               ('U', 2): 'u2', ('I', 2): 'i2', ('I', 1): 'i1'}
        dt = np.dtype([(fn if c == 1 else f'{fn}_{i}', fmt[(t, s)])
                       for fn, s, t, c in zip(fields, sizes, types, counts) for i in range(c)])
        if hdr['DATA'][0] == 'binary':
            a = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
        else:
            a = np.loadtxt(f, dtype=dt, max_rows=n)
    xyz = np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64)
    rgb = None
    if 'rgb' in fields:
        u = np.asarray(a['rgb']).view(np.uint32) if a['rgb'].dtype != np.uint32 else a['rgb']
        rgb = np.stack([(u >> 16) & 255, (u >> 8) & 255, u & 255], 1).astype(np.uint8)
    good = np.isfinite(xyz).all(1)
    return xyz[good], (rgb[good] if rgb is not None else None)


def start_transform(run):
    """start_area <- map from start_area.yaml (identity if absent)."""
    sx = sy = syaw = 0.0
    p = os.path.join(run, 'start_area.yaml')
    if os.path.exists(p):
        with open(p) as f:
            d = (yaml.safe_load(f) or {}).get('start_pose_in_area', {})
        sx, sy, syaw = float(d.get('x', 0)), float(d.get('y', 0)), float(d.get('yaw_deg', 0))
    c, s = math.cos(math.radians(syaw)), math.sin(math.radians(syaw))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return R, np.array([sx, sy, 0.0]), (sx, sy, syaw)


def read_cubes(path, R, t):
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as f:
        for row in csv.DictReader(f):
            if not row.get('x_m'):
                continue
            p = np.array([float(row['x_m']), float(row['y_m']), float(row['z_m'])])
            if row.get('frame', 'start_area') in ('map', 'odom'):
                p = R @ p + t          # older run: reported in the rover's own start frame
            out.append(dict(colour=row['colour'], x=p[0], y=p[1], z=p[2],
                            n=int(row.get('sightings') or 0), rng=row.get('closest_range_m', ''),
                            rivals=int(row.get('rival_clusters') or 0)))
    return out


# ---------------------------------------------------------------- grids
def grid_stats(xyz, res, bounds):
    """Per cell: ground (~10th percentile z), top z, count, z std."""
    x0, x1, y0, y1 = bounds
    nx, ny = int(np.ceil((x1 - x0) / res)), int(np.ceil((y1 - y0) / res))
    ix = ((xyz[:, 0] - x0) / res).astype(int)
    iy = ((xyz[:, 1] - y0) / res).astype(int)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    flat, zz = iy[ok] * nx + ix[ok], xyz[ok, 2]
    order = np.lexsort((zz, flat))
    f, z = flat[order], zz[order]
    first = np.r_[0, np.flatnonzero(np.diff(f)) + 1]
    last = np.r_[first[1:] - 1, len(f) - 1]
    cnt = last - first + 1
    zmin = np.full(nx * ny, np.nan)
    zmax = np.full(nx * ny, np.nan)
    count = np.zeros(nx * ny)
    zmin[f[first]] = z[first + (cnt * 0.1).astype(int)]
    zmax[f[first]] = z[last]
    count[f[first]] = cnt
    s1 = np.bincount(flat, zz, nx * ny)
    s2 = np.bincount(flat, zz * zz, nx * ny)
    m = np.maximum(count, 1)
    std = np.sqrt(np.maximum(s2 / m - (s1 / m) ** 2, 0))
    std[count < 5] = np.nan
    return [a.reshape(ny, nx) for a in (zmin, zmax, count, std)]


def orthophoto(xyz, rgb, bounds, r):
    """Colour of the highest point per r-cell; 1-2 px gaps filled from the neighbours."""
    x0, x1, y0, y1 = bounds
    nx, ny = int(np.ceil((x1 - x0) / r)), int(np.ceil((y1 - y0) / r))
    ix = ((xyz[:, 0] - x0) / r).astype(int)
    iy = ((xyz[:, 1] - y0) / r).astype(int)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    order = np.argsort(xyz[ok, 2])                       # higher points overwrite lower
    img = np.zeros((ny, nx, 3))
    have = np.zeros((ny, nx), bool)
    img[iy[ok][order], ix[ok][order]] = rgb[ok][order] / 255.0
    have[iy[ok][order], ix[ok][order]] = True
    if ndimage is not None and have.any():
        dist, (jy, jx) = ndimage.distance_transform_edt(~have, return_indices=True)
        fill = (~have) & (dist <= 2.0)
        img[fill] = img[jy[fill], jx[fill]]
        have |= fill
    return np.concatenate([img, have[..., None].astype(float)], 2)


# ---------------------------------------------------------------- figures
def new_fig(bounds):
    w = 11
    h = w * (bounds[3] - bounds[2]) / (bounds[1] - bounds[0]) + 0.8
    fig, ax = plt.subplots(figsize=(w, min(max(h, 4), 16)))
    ax.set_facecolor('#1b1b1b')
    return fig, ax


def decorate(ax, bounds, traj, cubes, start, title, legend=True):
    x0, x1, y0, y1 = bounds
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect('equal')
    ax.set_xticks(np.arange(np.ceil(x0), x1 + 1e-6, 1.0), minor=True)
    ax.set_yticks(np.arange(np.ceil(y0), y1 + 1e-6, 1.0), minor=True)
    ax.grid(which='minor', color='white', alpha=0.18, lw=0.5)
    ax.grid(which='major', color='white', alpha=0.40, lw=0.8)
    ax.set_xlabel('x [m]  (start-area frame, rule 11.7.3)')
    ax.set_ylabel('y [m]')
    ax.set_title(title, fontsize=12, fontweight='bold')
    if traj is not None and len(traj):
        ax.plot(traj[:, 0], traj[:, 1], color='#ffd54f', lw=1.3, alpha=0.9, label='rover path')
    # start-area frame axes at its origin, and where the rover actually started
    ax.annotate('', xy=(1.5, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color='#ff5252', lw=2))
    ax.annotate('', xy=(0, 1.5), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color='#69f0ae', lw=2))
    ax.text(1.55, -0.15, 'x', color='#ff5252', fontsize=9, fontweight='bold')
    ax.text(-0.3, 1.55, 'y', color='#69f0ae', fontsize=9, fontweight='bold')
    ax.plot(start[0], start[1], marker=(3, 0, start[2] - 90), ms=12, mfc='white', mec='black', mew=1,
            ls='none', label='rover start pose')
    for c in cubes:
        ax.plot(c['x'], c['y'], 's', ms=11, mfc=CUBE_COLOURS.get(c['colour'], 'k'), mec='black', mew=1.5)
        ax.add_patch(plt.Circle((c['x'], c['y']), 0.30, fill=False, ec='white', lw=1, ls='--'))
        ax.text(c['x'] + 0.4, c['y'] + 0.25, f"{c['colour']}\n({c['x']:.2f}, {c['y']:.2f})",
                color='white', fontsize=8, fontweight='bold',
                bbox=dict(boxstyle='round,pad=0.2', fc='black', alpha=0.55, lw=0))
    size = 5 if x1 - x0 > 15 else 1
    ax.add_artist(AnchoredSizeBar(ax.transData, size, f'{size} m', 'lower left', pad=0.5,
                                  color='white', frameon=False, size_vertical=0.08,
                                  fontproperties={'size': 9, 'weight': 'bold'}))
    if legend:
        ax.legend(loc='upper right', fontsize=8, framealpha=0.85)


def view_3d(xyz, rgb, path, title, n_max=900_000):
    if len(xyz) > n_max:
        idx = np.random.default_rng(0).choice(len(xyz), n_max, replace=False)
        xyz, rgb = xyz[idx], rgb[idx]
    fig = plt.figure(figsize=(14, 9), facecolor='#1e1e1e')
    ax = fig.add_subplot(projection='3d', facecolor='#1e1e1e')
    order = np.argsort(xyz[:, 2])                    # draw low first: tops stay visible
    xyz, rgb = xyz[order], rgb[order]
    ax.scatter(xyz[:, 0], xyz[:, 1], xyz[:, 2], c=np.clip(rgb / 255.0 * 1.15, 0, 1), s=1.6,
               marker='s', linewidths=0, depthshade=False)
    lo, hi = np.percentile(xyz, [1, 99], axis=0)
    span = max(hi[0] - lo[0], hi[1] - lo[1])
    mid = (lo + hi) / 2
    ax.set_xlim(mid[0] - span / 2, mid[0] + span / 2)
    ax.set_ylim(mid[1] - span / 2, mid[1] + span / 2)
    ax.set_zlim(lo[2], lo[2] + span / 3)
    ax.set_box_aspect((1, 1, 1 / 3), zoom=1.45)
    ax.view_init(elev=32, azim=-130)
    fig.subplots_adjust(0, 0, 1, 0.95)
    ax.set_axis_off()
    ax.set_title(title, color='white', fontsize=13, fontweight='bold')
    fig.savefig(path, dpi=170, facecolor=fig.get_facecolor())
    plt.close(fig)


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description='Site Preparation map report')
    ap.add_argument('run', nargs='?')
    ap.add_argument('--truth', help='cube ground truth YAML in the start-area frame')
    ap.add_argument('--arena', nargs=4, type=float, metavar=('X0', 'X1', 'Y0', 'Y1'))
    a = ap.parse_args()
    run = a.run
    if run is None:
        runs = sorted(glob.glob(os.path.expanduser('~/rover_maps/**/site_prep_*'), recursive=True),
                      key=os.path.getmtime)
        if not runs:
            sys.exit('no run folder given and no ~/rover_maps/**/site_prep_* found')
        run = runs[-1]
    run = os.path.expanduser(run)
    out = os.path.join(run, 'report')
    os.makedirs(out, exist_ok=True)
    print(f'map report for {run}')

    R, t, start = start_transform(run)
    meta = {}
    if os.path.exists(os.path.join(run, 'dense_map.json')):
        with open(os.path.join(run, 'dense_map.json')) as f:
            meta = json.load(f)
    if os.path.exists(os.path.join(run, 'dense_map.pcd')):
        src = 'dense_map.pcd'
        geo, rgb = read_pcd(os.path.join(run, src))           # already in start_area
    elif os.path.exists(os.path.join(run, 'map.pcd')):
        src = 'map.pcd'
        geo, rgb = read_pcd(os.path.join(run, src))
        geo = geo @ R.T + t
    else:
        sys.exit('neither dense_map.pcd nor map.pcd in the run folder')
    print(f'  {src:15s} {len(geo)} points')
    traj = None
    tp = os.path.join(run, 'trajectory.tum')
    if os.path.exists(tp):
        tt = np.loadtxt(tp, ndmin=2)
        if len(tt):
            traj = (tt[:, 1:4] @ R.T + t)[:, :2]
    cubes = read_cubes(os.path.join(run, 'cubes.csv'), R, t)
    print(f'  cubes.csv       {len(cubes)} cubes')
    truth = {}
    if a.truth:
        with open(os.path.expanduser(a.truth)) as f:
            truth = (yaml.safe_load(f) or {}).get('cubes', {})

    # extent: drop the far, sparse returns (keep 99 % of the points)
    lo_q, hi_q = np.percentile(geo[:, :2], [0.5, 99.5], axis=0)
    if a.arena:
        lo_q = np.minimum(lo_q, [a.arena[0], a.arena[2]])
        hi_q = np.maximum(hi_q, [a.arena[1], a.arena[3]])
    bounds = (float(np.floor(lo_q[0] - 1)), float(np.ceil(hi_q[0] + 1)),
              float(np.floor(lo_q[1] - 1)), float(np.ceil(hi_q[1] + 1)))
    res = 0.10
    ground, top, count, zstd = grid_stats(geo, res, bounds)
    known = np.isfinite(ground)
    extent = [bounds[0], bounds[1], bounds[2], bounds[3]]
    voxel = float(meta.get('voxel_m', 0.10 if src == 'map.pcd' else 0.05))
    img_res = max(voxel, 0.025)

    # 1. orthophoto
    fig, ax = new_fig(bounds)
    if rgb is not None:
        ax.imshow(orthophoto(geo, rgb, bounds, img_res), origin='lower', extent=extent,
                  interpolation='nearest')
        title = f'Site orthophoto - lidar geometry, ZED 2i colour ({img_res * 100:.1f} cm pixels)'
    else:
        ax.imshow(np.where(known, top, np.nan), origin='lower', extent=extent, cmap='gray')
        title = 'Site top view (lidar height, no colour)'
    decorate(ax, bounds, traj, cubes, start, title)
    fig.tight_layout()
    fig.savefig(os.path.join(out, '1_orthophoto.png'), dpi=200)
    plt.close(fig)

    # 2. elevation: hill-shaded ground height, 10 cm contours
    fig, ax = new_fig(bounds)
    vmin, vmax = np.nanpercentile(ground, [2, 98]) if known.any() else (0.0, 1.0)
    filled = np.where(known, ground, np.nanmedian(ground) if known.any() else 0.0)
    shaded = LightSource(azdeg=315, altdeg=40).shade(
        filled, cmap=plt.get_cmap('terrain'), vmin=vmin, vmax=vmax, vert_exag=3, dx=res, dy=res,
        blend_mode='soft')
    shaded[..., 3] = known
    ax.imshow(shaded, origin='lower', extent=extent)
    if known.sum() > 100:
        levels = np.arange(np.floor(vmin * 10) / 10, vmax + 0.1, 0.1)
        if len(levels) > 1:
            xs = np.linspace(bounds[0] + res / 2, bounds[1] - res / 2, ground.shape[1])
            ys = np.linspace(bounds[2] + res / 2, bounds[3] - res / 2, ground.shape[0])
            ax.contour(xs, ys, np.where(known, filled, np.nan), levels=levels, colors='black',
                       linewidths=0.4, alpha=0.5)
    sm = plt.cm.ScalarMappable(cmap='terrain', norm=plt.Normalize(vmin, vmax))
    fig.colorbar(sm, ax=ax, fraction=0.035, label='ground height [m]')
    decorate(ax, bounds, traj, cubes, start, 'Elevation - hill-shaded, 10 cm grid, 10 cm contours')
    fig.tight_layout()
    fig.savefig(os.path.join(out, '2_elevation.png'), dpi=170)
    plt.close(fig)

    # 3. hazards
    gy, gx = np.gradient(np.where(known, ground, np.nan), res)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    step = top - ground
    cls = np.full(ground.shape, np.nan)
    cls[known] = 0
    cls[known & ((slope > 15) | (step > 0.10))] = 1
    cls[known & ((slope > 25) | (step > 0.20))] = 2
    fig, ax = new_fig(bounds)
    ax.imshow(cls, origin='lower', extent=extent, interpolation='nearest',
              cmap=ListedColormap(['#43a047', '#fbc02d', '#e53935']), vmin=-0.5, vmax=2.5)
    decorate(ax, bounds, traj, cubes, start, 'Traversability for site preparation', legend=False)
    ax.legend(handles=[Patch(color='#43a047', label='traversable (< 15°, step < 10 cm)'),
                       Patch(color='#fbc02d', label='caution (15–25°, step 10–20 cm)'),
                       Patch(color='#e53935', label='hazard (> 25° or step > 20 cm)')],
              loc='upper right', fontsize=8, framealpha=0.85)
    fig.tight_layout()
    fig.savefig(os.path.join(out, '3_hazards.png'), dpi=170)
    plt.close(fig)

    # completeness: holes inside the explored footprint
    region = known.copy()
    if ndimage is not None and known.any():
        region = ndimage.binary_fill_holes(ndimage.binary_closing(known, iterations=5)) | known
    holes = region & ~known

    # 4. coverage / density
    fig, ax = new_fig(bounds)
    dens = np.where(known, count / (res * res), np.nan)
    im = ax.imshow(dens, origin='lower', extent=extent, cmap='viridis', interpolation='nearest',
                   norm=LogNorm(vmin=max(np.nanpercentile(dens, 2), 1.0),
                                vmax=max(np.nanpercentile(dens, 99.5), 2.0)))
    hol = np.zeros(holes.shape + (4,))
    hol[holes] = (1.0, 0.2, 0.8, 0.9)
    ax.imshow(hol, origin='lower', extent=extent, interpolation='nearest')
    if a.arena:
        ax.add_patch(plt.Rectangle((a.arena[0], a.arena[2]), a.arena[1] - a.arena[0],
                                   a.arena[3] - a.arena[2], fill=False, ec='white', lw=1.5, ls='--'))
    fig.colorbar(im, ax=ax, fraction=0.035, label='points per m² (10 cm cells)')
    decorate(ax, bounds, traj, cubes, start,
             'Coverage - point density; magenta: holes inside the mapped area', legend=False)
    fig.tight_layout()
    fig.savefig(os.path.join(out, '4_coverage.png'), dpi=170)
    plt.close(fig)

    # 5. 3-D view (camera colour, or height-coloured when the map has no colour)
    if rgb is not None:
        view_3d(geo, rgb.astype(float), os.path.join(out, '5_3d_view.png'),
                'Coloured 3-D site map (Mid-360 lidar + ZED 2i)')
    else:
        zlo, zhi = np.percentile(geo[:, 2], [2, 98])
        hcol = plt.get_cmap('terrain')(np.clip((geo[:, 2] - zlo) / max(zhi - zlo, 1e-6), 0, 1))[:, :3]
        view_3d(geo, hcol * 255.0, os.path.join(out, '5_3d_view.png'),
                '3-D site map (Mid-360 lidar, coloured by height)')

    np.savez_compressed(os.path.join(out, 'elevation.npz'), ground=ground, top=top, count=count,
                        resolution=res, origin=np.array([bounds[0], bounds[2]]), frame='start_area')

    # ------------------------------------------------ numbers
    area = known.sum() * res * res
    cells = count[known]
    mean_dens = cells.mean() / (res * res) if known.any() else 0.0
    med_dens = np.median(cells) / (res * res) if known.any() else 0.0
    spacing = 1.0 / math.sqrt(med_dens) if med_dens > 0 else float('nan')
    completeness = 100.0 * known.sum() / max(region.sum(), 1)
    flat = known & (slope < 5) & (step < 0.05) & np.isfinite(zstd)
    thickness = float(np.nanmedian(zstd[flat])) if flat.any() else float('nan')
    path_len = float(np.sum(np.hypot(*np.diff(traj, axis=0).T))) \
        if traj is not None and len(traj) > 1 else 0.0
    haz = [(cls == k).sum() * res * res for k in (0, 1, 2)]
    corr = meta.get('correction_m', {})
    arena_cov = None
    if a.arena:
        xs = bounds[0] + res * (np.arange(known.shape[1]) + 0.5)
        ys = bounds[2] + res * (np.arange(known.shape[0]) + 0.5)
        inside = ((xs[None, :] >= a.arena[0]) & (xs[None, :] <= a.arena[1])
                  & (ys[:, None] >= a.arena[2]) & (ys[:, None] <= a.arena[3]))
        arena_cov = 100.0 * (known & inside).sum() / max(inside.sum(), 1)

    lines = ['# Site map - ARCh Site Preparation, Activity 4', '',
             f'Run: `{run}`', '',
             '## Coordinate frame (rule 11.7.3)', '',
             '- Every coordinate below and in every image is in the **start-area frame** given at the '
             'task briefing: x and y on the ground, z up, metres.',
             f'- The rover started at **({start[0]:.2f}, {start[1]:.2f}) m, heading {start[2]:.0f}°** in '
             'that frame (measured at set-up, `start_pose:=`); the lidar map is tied to it by a fixed '
             'transform, so the map, the path and the cubes share one frame.', '',
             '## Cube positions (rule 11.7.3)', '']
    head = '| cube | x [m] | y [m] | z [m] | sightings | closest view [m] | other candidates |'
    rule = '|---|---|---|---|---|---|---|'
    if truth:
        head += ' error [m] | points |'
        rule += '---|---|'
    lines += [head, rule]
    pts_total = 0
    for col in ('red', 'green', 'blue', 'white'):
        c = next((c for c in cubes if c['colour'] == col), None)
        if c is None:
            row = f'| {col} | not found | | | 0 | | |' + (' | 0 |' if truth else '')
        else:
            row = (f"| {col} | {c['x']:.2f} | {c['y']:.2f} | {c['z']:.2f} | {c['n']} | {c['rng']} | "
                   f"{c['rivals']} |")
            if truth and col in truth:
                e = math.hypot(c['x'] - truth[col]['x'], c['y'] - truth[col]['y'])
                p = 5 if e <= 0.30 else 2 if e <= 0.60 else 0
                pts_total += p
                row += f' {e:.2f} | {p} |'
        lines.append(row)
    if truth:
        lines += ['', f'Ground-truth score (rule 11.7.4): **{pts_total} / 20**.']
    depth_r = meta.get('ranges_m', {}).get('depth', 3.5)
    lines += ['', 'Each position is the weighted mean of all sightings of the winning cluster '
              '(closer views weigh more); "other candidates" are rival clusters of the same colour.', '',
              '## Map products and why (rule 11.7.7.1-2)', '',
              '| product | file | resolution | purpose |', '|---|---|---|---|',
              f'| Coloured 3-D point cloud | `dense_map.pcd` | {voxel * 100:.1f} cm voxels | the master '
              'record: lidar-accurate geometry with true colour; every other product (meshes, volumes, '
              'new layers) can be derived from it |',
              f'| Orthophoto | `1_orthophoto.png` | {img_res * 100:.1f} cm | what is where - regolith, '
              'rocks, lander, markings, cubes - readable at a glance |',
              '| Elevation + contours | `2_elevation.png`, `elevation.npz` | 10 cm grid, 10 cm contours | '
              'grading, cut/fill and drainage planning for site preparation |',
              '| Traversability | `3_hazards.png` | 10 cm | safe routes for rovers and construction '
              'equipment; where the ground needs clearing |',
              '| Coverage | `4_coverage.png` | 10 cm | where the data is dense, thin or missing - what '
              'the map can and cannot support |',
              '| 3-D view | `5_3d_view.png` | - | context for the judges |', '',
              '## Map quality (rule 11.7.7.3)', '',
              f'- **Coverage:** {area:.0f} m² mapped; extent {bounds[1] - bounds[0]:.0f} × '
              f'{bounds[3] - bounds[2]:.0f} m; rover path {path_len:.0f} m'
              + (f'; **{arena_cov:.0f} % of the arena**' if arena_cov is not None else ''),
              f'- **Completeness:** {completeness:.1f} % of the explored footprint has data '
              f'({holes.sum() * res * res:.1f} m² of holes, magenta in `4_coverage.png`); '
              f'{100 * meta.get("coloured_fraction", 0):.0f} % of the points carry camera colour',
              f'- **Resolution:** {len(geo):,} points at {voxel * 100:.1f} cm; median density '
              f'{med_dens:,.0f} pts/m² (mean {mean_dens:,.0f}), about one point every '
              f'{spacing * 100:.1f} cm on the ground',
              f'- **Accuracy:** surface thickness on flat ground {thickness * 100:.1f} cm (median spread '
              'of the points within 10 cm cells: sensor noise plus registration error); '
              + (f'ScanContext loop closure corrected FAST-LIO drift by up to {corr.get("max", 0):.2f} m '
                 f'(mean {corr.get("mean", 0):.2f} m) and the whole map was re-placed on the corrected '
                 'path' if corr.get('max', 0) > 0 else 'FAST-LIO lidar-inertial odometry, no loop-closure '
                 'correction was needed')
              + '; cube positions fused over all sightings',
              f'- **Traversability:** {haz[0]:.0f} m² traversable, {haz[1]:.0f} m² caution, '
              f'{haz[2]:.0f} m² hazard', '',
              '## How it was made', '',
              '- Livox Mid-360 lidar + IMU -> FAST-LIO2 (lidar-inertial odometry, motion-deskewed scans) '
              '-> ScanContext loop closure (SC-PGO) -> every full-resolution scan kept in local submaps '
              'and re-placed on the loop-closed path.',
              '- ZED 2i: each lidar point coloured from the camera frames that saw it (z-buffered, '
              f'weighted towards close, central views), plus stereo depth points within {depth_r} m.',
              '- Rasters at 10 cm: ground = 10th-percentile height per cell, top = highest point.']
    with open(os.path.join(out, 'summary.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'  wrote {out}/: 1_orthophoto 2_elevation 3_hazards 4_coverage 5_3d_view .png, '
          'elevation.npz, summary.md')
    print(f'  coverage {area:.0f} m², completeness {completeness:.1f} %, median {med_dens:.0f} pts/m², '
          f'thickness {thickness * 100:.1f} cm, path {path_len:.0f} m, {len(cubes)}/4 cubes'
          + (f', truth score {pts_total}/20' if truth else ''))


if __name__ == '__main__':
    main()
