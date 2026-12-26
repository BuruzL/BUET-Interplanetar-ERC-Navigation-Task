#!/usr/bin/env python3
"""Generate the ARCh 2027 OUTDOOR arena (Site Preparation Task, chapter 11).

Built for Activity 4, Exploratory Mapping (rule 11.7, 35 points) - the second
software-scored task alongside Task 12's autonomous phase. The v1.0 changelog
puts the two together explicitly: "The combined points available for autonomy
in this task and mapping in the Site Preparation Task is now 85."

WHAT THE RULES PIN DOWN
-----------------------
  8.3.1   outdoor arena "no smaller than 15 x 15 m, and up to 35 x 35 m",
          dry fine-grained sand
  8.3.2.1 supply caches, footprints 1 x 1 m to 3 x 3 m, varying height
  8.3.2.2 rocks from passable 20 cm up to 1 m that must be avoided
  8.3.2.3 sand ridges and craters, possibly impassable
  8.3.3   targets are placed so large terrain features CAN be avoided
  8.3.4   20 cm rocks/drops and 30 deg / 0.5 m embankments may need traversing
  9.5.1   lander egress ramp: 1.6 m wide, 20 deg decline
  11.4    Activity 1 - leave the start gate and descend the lander ramp (5 pts)
  11.7.2  four 100 x 100 x 100 mm cubes: red, green, blue, white
  11.7.3  report their coordinates in a frame defined relative to the START AREA
  11.7.4  5 pts per cube within 300 mm; 2 pts within 600 mm

The exact layout is NOT published - teams get the real briefing on the day
(11.7.3 says the coordinate system "will be provided to teams in the task
briefing"). So every constant here is a plausible instance, not the truth. The
point is to exercise the pipeline against the published CONSTRAINTS.

NOTE ON SLOPE: rule 8.3.4 says 30 deg embankments may be necessary to traverse,
but nav2_params_terrain.yaml currently sets max_slope_deg: 20.0. The embankment below
is built at 30 deg on purpose so that conflict shows up in simulation rather
than on the day. Rule 8.3.3 does say targets can be reached without crossing
large features, so refusing the 30 deg slope is a legitimate strategy - but it
should be a decision, not a surprise.

COORDINATE FRAME: origin at the centre of the START AREA, +X into the arena.
That is deliberately the frame rule 11.7.3 asks results in, so cube coordinates
can be reported straight out of the odom frame with no extra transform.
"""
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.normpath(os.path.join(HERE, '..', 'models', 'arch_site_prep'))
WORLDS = os.path.normpath(os.path.join(HERE, '..', 'worlds'))

# ---------------------------------------------------------------- geometry
# 25 x 25 m: mid-range of rule 8.3.1's 15..35 m. Larger costs RTF roughly with
# the area, so raise this only when testing drift at full scale.
LEN_X, LEN_Y = 25.0, 25.0
X_MIN, X_MAX = -5.0, LEN_X - 5.0      # room behind the start area for the lander
Y_MIN, Y_MAX = -LEN_Y / 2.0, LEN_Y / 2.0

# Mesh resolution. Coarser than the indoor arena because the area is 15x
# bigger: 0.10 m still resolves everything FastDEM can (its grid is 0.10 m)
# and every lidar return (beam spacing is ~5 cm horizontally at 5 m).
VISUAL_RES = 0.10
# 0.35 m, not 0.20. The ground is the only trimesh the wheels ever touch, and
# ODE's cost for it scales with triangle count: at 0.20 m this arena's
# collision mesh was 31,250 triangles (the 10 x 4 m indoor arena's is 8,000)
# and gz-sim pinned one core at RTF 0.27 while the machine as a whole sat at
# barely half load - single-thread bound inside physics, not CPU starved.
# 0.35 m still puts ~5 samples across the narrowest crater (0.95 m radius) and
# ~2.5 across the embankment face, which is what the wheels actually feel.
# The VISUAL mesh stays at 0.10 m: that is what the GPU lidar renders, so
# coarsening it would degrade perception rather than just contact.
COLLISION_RES = 0.20

INSCRIBED_RADIUS = 0.412075           # half the measured outer-face width
# Rover footprint in base_footprint: wheel centres fore-aft, outer wheel faces
# sideways, from the dimensions measured on the rover.
FOOT_X0, FOOT_X1 = -0.52017, 0.37305
FOOT_Y0, FOOT_Y1 = -0.412075, 0.412075
GROUND_SPAWN = (0.0, 0.0)             # start-area centre, on the ground

# ------------------------------------------------------------ lander / start
LANDER_DECK_H = 0.60                  # deck height above local ground
RAMP_W = 1.60                         # rule 9.5.1
RAMP_DEG = 20.0                       # rule 9.5.1
RAMP_RUN = LANDER_DECK_H / np.tan(np.radians(RAMP_DEG))
# Deck sits far enough back that the ramp's foot clears the start area. At
# -2.2 the ramp reached x=+0.35 while the rover's footprint spans -0.52..+0.37,
# so the ground spawn was INSIDE the ramp: the rover was slowly extruded out of
# it, climbing 41 mm over 25 s with zero reversals, and the permanent deep
# contact was dragging real-time factor down. check_spawn_clear() now fails the
# build if this ever comes back.
DECK_X, DECK_Y = -3.6, 0.0            # deck centre; ramp runs toward +X
DECK_SX, DECK_SY = 1.8, 2.2

# ------------------------------------------------------------------ terrain
# (x, y, amplitude, sigma) - broad rolling relief, well inside the 20 deg limit
DUNES = [
    (6.0,  6.5,  0.45, 3.2),
    (14.0, -5.0, 0.55, 3.8),
    (18.5, 7.5,  0.40, 3.0),
    (9.0, -9.0,  0.35, 2.6),
]
# (x, y, radius, depth) - rule 8.3.2.3
CRATERS = [
    (8.5,  1.5,  1.30, 0.30),
    (16.0, 3.0,  0.95, 0.22),
    (12.0, -7.5, 1.60, 0.35),
]
# Sand ridges (rule 8.3.2.3) - long, steep-sided: (x0, y0, x1, y1, height,
# sigma). Peak flank slope ~ height / (sigma * 1.65): 0.60 / 0.85 -> ~23 deg,
# just over the planner's 20 deg, so they are real "high slope" terrain the
# rover must judge, while every cube stays reachable around them (8.3.3).
RIDGES = [
    (1.5,  8.5,  9.5, 11.0, 0.60, 0.85),
    (9.5, -12.0, 15.5, -10.6, 0.55, 0.80),
]
# Tall mounds: (x, y, height, sigma). 0.9 / 1.25 -> ~25 deg flanks.
MOUNDS = [
    (16.0, 10.8, 0.90, 1.25),
    (-2.8,  8.8, 0.80, 1.30),
]
# Wind ripples + gentle unevenness everywhere outside the start area: real
# sand is never a smooth surface, and the texture in the lidar returns is
# what keeps FAST-LIO honest on otherwise flat ground.
RIPPLE_AMP, RIPPLE_WAVELEN, RIPPLE_DIR_DEG = 0.012, 0.65, 35.0
BUMP_AMP = 0.035                      # broad unevenness, ~2-4 m wavelengths

# Embankment per rule 8.3.4: 30 deg face, 0.5 m high. Deliberately steeper
# than nav2's max_slope_deg so the terrain layer must reject it.
EMBANK = dict(x0=19.0, y0=-11.0, y1=-2.0, height=0.50, slope_deg=30.0,
              y_taper=1.5)

# Start area is held flat out to FLAT_RADIUS, then terrain fades back in
# over FLAT_BLEND metres.
START_CX, START_CY = 0.0, 0.0
FLAT_RADIUS, FLAT_BLEND = 4.0, 3.0

# ---------------------------------------------------------------- obstacles
# Supply caches (8.3.2.1): (x, y, size_x, size_y, height)
CACHES = [
    (5.5,  -3.0, 1.0, 1.0, 0.55),
    (13.0,  8.0, 2.0, 2.0, 0.80),
    (19.5, -0.5, 3.0, 3.0, 1.10),
]
# Rocks (8.3.2.2): (x, y, size). >= 0.40 m must be driven around; the small
# ones are the rule 11.5 clearing rocks (8/11/15/17 cm).
ROCKS = [
    (4.0,  2.5,  0.25), (7.5,  -1.0, 0.35), (10.5,  4.5, 0.90),
    (15.0, -3.0, 0.60), (11.0,  9.5, 0.45), (17.0,  5.5, 1.00),
    (19.0,  9.0, 0.30), (6.5,   9.5, 0.55), (14.5, -10.0, 0.75),
    # rule 11.5 clearing rocks, clustered in a designated area
    (3.0, -7.0, 0.08), (3.6, -7.4, 0.08), (3.2, -8.0, 0.11),
    (3.9, -8.3, 0.11), (2.8, -8.8, 0.15), (3.5, -9.3, 0.17),
]
ROCK_COLLECTION_ZONE = (6.5, -8.5, 2.0, 2.0)     # x, y, sx, sy (within 5 m)
N_STONES = 45                                    # scattered small stones, 5-25 cm
PAVER_ZONE = (2.5, 4.5, 1.05, 1.05)              # ~1.1 m^2, rule 11.6.1

# ------------------------------------------------------- mapping cube targets
# Rule 11.7.2: four 100 mm cubes, red/green/blue/white, "spread throughout the
# arena". Placed at a spread of ranges and bearings from the start area so the
# detector is tested at its limits, not just up close. Kept clear of the
# obstacles above so a failure is a PERCEPTION failure, not an occlusion one.
CUBE_SIZE = 0.10
CUBES = [
    ('red',   (7.2,  -5.5), (0.80, 0.05, 0.05)),
    ('green', (12.5,  6.2), (0.05, 0.65, 0.10)),
    ('blue',  (18.0, -6.8), (0.05, 0.10, 0.75)),
    ('white', (19.0,  4.0), (0.92, 0.92, 0.90)),
]


def scatter_stones():
    """Small stones strewn over the sand (deterministic). Kept off the start
    area and ramp, the zones, and 1 m around every cube, cache and rock."""
    rng = np.random.default_rng(2027)
    out = []
    keep_out = [(0.0, 0.0, 4.6)]
    keep_out += [(x, y, 1.0) for _n, (x, y), _c in CUBES]
    keep_out += [(x, y, max(sx, sy) / 2 + 0.8) for (x, y, sx, sy, _h) in CACHES]
    keep_out += [(x, y, s / 2 + 0.6) for (x, y, s) in ROCKS]
    keep_out += [(z[0], z[1], 1.8) for z in (ROCK_COLLECTION_ZONE, PAVER_ZONE)]
    while len(out) < N_STONES:
        x = rng.uniform(X_MIN + 1.0, X_MAX - 1.0)
        y = rng.uniform(Y_MIN + 1.0, Y_MAX - 1.0)
        if x < 2.0 and abs(y) < 3.0:                 # lander, ramp, start
            continue
        if any(np.hypot(x - kx, y - ky) < kr for kx, ky, kr in keep_out):
            continue
        s = float(rng.choice([0.05, 0.07, 0.09, 0.12, 0.16, 0.20, 0.25],
                             p=[.22, .2, .18, .15, .12, .08, .05]))
        out.append((round(x, 2), round(y, 2), s))
        keep_out.append((x, y, s / 2 + 0.3))
    return out


# ------------------------------------------------------------------ terrain fn
def terrain_z(x, y):
    """Ground height at (x, y). Shared by the mesh writer and every prop, so
    objects sit ON the surface instead of floating or sinking - the crater
    arena needed several rebuilds to learn that lesson."""
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    z = np.zeros(np.broadcast(x, y).shape, dtype=float)

    for (cx, cy, amp, sig) in DUNES:
        z = z + amp * np.exp(-((x - cx) ** 2 + (y - cy) ** 2) / (2.0 * sig ** 2))

    for (cx, cy, r, d) in CRATERS:
        rr = np.hypot(x - cx, y - cy)
        inside = rr < r
        z = np.where(inside, z - d * (1.0 - (rr / np.maximum(r, 1e-9)) ** 2), z)
        # Raised rim, as a half-sine that is ZERO at both ends. The obvious
        # linear taper (full height at rr=r, falling to 0 at 1.25r) leaves a
        # step of 0.12*d right at the rim, and a step is an infinite slope: it
        # showed up as a 51.8 deg reading in check_slopes() on ground that is
        # supposed to be gentle. Every feature here has to close continuously.
        rim = (rr >= r) & (rr < r * 1.25)
        z = np.where(rim, z + d * 0.12 * np.sin(
            np.pi * np.clip((rr - r) / (0.25 * r), 0.0, 1.0)), z)

    # Embankment: flat top beyond x0, linear face over the run implied by the
    # slope. Tapered at BOTH ends of its y band - a hard band edge is a
    # vertical 0.5 m cliff, which is not a feature the rules describe and which
    # the terrain layer would mark lethal for the wrong reason.
    e = EMBANK
    run = e['height'] / np.tan(np.radians(e['slope_deg']))
    taper = e.get('y_taper', 1.5)
    wy = np.clip(np.minimum(y - e['y0'], e['y1'] - y) / taper, 0.0, 1.0)
    wy = wy * wy * (3.0 - 2.0 * wy)                      # smoothstep
    prof = np.where(
        x <= e['x0'], 0.0,
        np.where(x <= e['x0'] + run,
                 e['height'] * (x - e['x0']) / run,
                 e['height']))
    z = z + prof * wy

    for (x0, y0, x1, y1, h, sig) in RIDGES:
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        t = np.clip(((x - x0) * dx + (y - y0) * dy) / L2, 0.0, 1.0)
        d = np.hypot(x - (x0 + t * dx), y - (y0 + t * dy))
        z = z + h * np.exp(-d * d / (2.0 * sig * sig))

    for (cx, cy, h, sig) in MOUNDS:
        z = z + h * np.exp(-((x - cx) ** 2 + (y - cy) ** 2) / (2.0 * sig * sig))

    # ripples: one dominant direction, slightly wavy crests. Faded out over a
    # wider radius than the big features so the lander stands level.
    fine = np.clip((np.hypot(x - START_CX, y - START_CY) - 6.5) / 2.0, 0.0, 1.0)
    z0 = z
    a = np.radians(RIPPLE_DIR_DEG)
    u = x * np.cos(a) + y * np.sin(a)
    v = -x * np.sin(a) + y * np.cos(a)
    z = z + RIPPLE_AMP * np.sin(2 * np.pi * (u + 0.12 * np.sin(v * 0.9)) / RIPPLE_WAVELEN)
    # broad unevenness: a few fixed random waves (deterministic, smooth)
    for (kx, ky, ph, w) in [(0.31, 0.17, 1.3, 1.0), (-0.22, 0.41, 4.1, 0.8),
                            (0.53, -0.29, 2.2, 0.6), (0.11, -0.63, 5.0, 0.5)]:
        z = z + BUMP_AMP * w * np.sin(2 * np.pi * (kx * x + ky * y) / 2.0 + ph) / 2.9
    z = z0 + (z - z0) * fine

    # Flatten the start area. FAST-LIO derives gravity from the first ~20 IMU
    # samples assuming a stationary, LEVEL rover, and the lander deck has to
    # stand on flat ground. Everything is faded back in smoothly so no step is
    # introduced at the boundary.
    r0 = np.hypot(x - START_CX, y - START_CY)
    w0 = np.clip((r0 - FLAT_RADIUS) / FLAT_BLEND, 0.0, 1.0)
    z = z * (w0 * w0 * (3.0 - 2.0 * w0))
    return z


def flatten_start_area():
    """The start area must be level: FAST-LIO estimates gravity from the first
    ~20 IMU samples assuming the rover is stationary AND level, and the lander
    deck has to sit on flat ground. Verified rather than assumed."""
    xs = np.linspace(DECK_X - 2.0, DECK_X + RAMP_RUN + 2.0, 40)
    ys = np.linspace(-2.5, 2.5, 30)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    Z = terrain_z(X, Y)
    return float(np.abs(Z).max())


# --------------------------------------------------------------------- checks
def check_cube_placement():
    """Every cube must be clear of obstacles and inside the arena, or a missed
    detection is ambiguous between 'the detector failed' and 'it was hidden'."""
    problems = []
    for name, (cx, cy), _rgb in CUBES:
        if not (X_MIN + 0.5 < cx < X_MAX - 0.5 and Y_MIN + 0.5 < cy < Y_MAX - 0.5):
            problems.append(f'{name} cube at ({cx}, {cy}) is outside the arena')
        for (rx, ry, s) in ROCKS:
            if np.hypot(cx - rx, cy - ry) < s / 2 + 0.4:
                problems.append(f'{name} cube is inside rock at ({rx}, {ry})')
        for (qx, qy, sx, sy, _h) in CACHES:
            if abs(cx - qx) < sx / 2 + 0.4 and abs(cy - qy) < sy / 2 + 0.4:
                problems.append(f'{name} cube is inside cache at ({qx}, {qy})')
    return problems


def check_slopes():
    """Report the steepest ground slope, and how much of the arena exceeds the
    planner's max_slope_deg. Anything above it is terrain the rover will refuse
    - fine if it is avoidable (rule 8.3.3), fatal if it rings a target."""
    res = 0.20
    xs = np.arange(X_MIN, X_MAX, res)
    ys = np.arange(Y_MIN, Y_MAX, res)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    Z = terrain_z(X, Y)
    dzdx, dzdy = np.gradient(Z, res, res)
    slope = np.degrees(np.arctan(np.hypot(dzdx, dzdy)))
    return slope.max(), float((slope > 20.0).mean() * 100.0)


def check_spawn_clear():
    """The ground spawn must not intersect any solid.

    Learned the hard way: with the deck at x=-2.2 the egress ramp's foot
    reached x=+0.35 and the rover's footprint spans -0.52..+0.37, so spawning
    at the origin put the rover INSIDE the ramp. Gazebo does not reject that -
    it resolves the penetration gradually, capped by max_vel, so the rover rose
    41 mm over 25 s while permanently in deep contact. The visible symptom was
    a poor real-time factor, which sent me looking at sensors, triangle counts
    and contact stiffness for a long time before the actual cause. A cheap
    geometric check beats that search.
    """
    sx, sy = GROUND_SPAWN
    rx0, rx1 = sx + FOOT_X0, sx + FOOT_X1
    ry0, ry1 = sy + FOOT_Y0, sy + FOOT_Y1
    problems = []

    def overlaps(ax0, ax1, ay0, ay1, what):
        if rx0 < ax1 and ax0 < rx1 and ry0 < ay1 and ay0 < ry1:
            problems.append(
                f'ground spawn footprint x[{rx0:.2f},{rx1:.2f}] y[{ry0:.2f},{ry1:.2f}] '
                f'intersects {what} x[{ax0:.2f},{ax1:.2f}] y[{ay0:.2f},{ay1:.2f}]')

    run = RAMP_RUN
    ramp_cx = DECK_X + DECK_SX / 2 + run / 2
    overlaps(ramp_cx - run / 2, ramp_cx + run / 2,
             DECK_Y - RAMP_W / 2, DECK_Y + RAMP_W / 2, 'the lander ramp')
    overlaps(DECK_X - DECK_SX / 2, DECK_X + DECK_SX / 2,
             DECK_Y - DECK_SY / 2, DECK_Y + DECK_SY / 2, 'the lander deck')
    for (x, y, sz) in ROCKS:
        overlaps(x - sz / 2, x + sz / 2, y - sz / 2, y + sz / 2, f'rock at ({x},{y})')
    for (x, y, cx, cy, _h) in CACHES:
        overlaps(x - cx / 2, x + cx / 2, y - cy / 2, y + cy / 2, f'cache at ({x},{y})')
    for name, (x, y), _rgb in CUBES:
        overlaps(x - CUBE_SIZE / 2, x + CUBE_SIZE / 2,
                 y - CUBE_SIZE / 2, y + CUBE_SIZE / 2, f'the {name} cube')
    return problems


# ---------------------------------------------------------------------- mesh
def make_mesh(res, name):
    """Ground as an explicit OBJ in arena coordinates.

    Same reasoning as the indoor arena: a Gazebo heightmap transposes rows
    against world X/Y and must be square, whereas mesh vertices are written
    directly in arena coordinates so features land exactly where the constants
    say. Vertex normals are MANDATORY - without them dartsim logs "submesh does
    not have a normal count [0]" and then segfaults inside OdeMesh::fillArrays,
    taking Gazebo down with it.
    """
    nx = int(round((X_MAX - X_MIN) / res)) + 1
    ny = int(round((Y_MAX - Y_MIN) / res)) + 1
    xs = np.linspace(X_MIN, X_MAX, nx)
    ys = np.linspace(Y_MIN, Y_MAX, ny)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    Z = terrain_z(X, Y)

    dzdx, dzdy = np.gradient(Z, xs, ys)
    N = np.stack([-dzdx, -dzdy, np.ones_like(Z)], axis=-1)
    N /= np.linalg.norm(N, axis=-1, keepdims=True)

    os.makedirs(os.path.join(MODEL, 'meshes'), exist_ok=True)
    obj = os.path.join(MODEL, 'meshes', f'{name}.obj')

    lines = ['# GENERATED - see ARCh/arch_missions/scripts/generate_arch_site_prep.py',
             'mtllib ground.mtl', 'usemtl sand']
    lines += [f'v {X[i, j]:.4f} {Y[i, j]:.4f} {Z[i, j]:.4f}'
              for i in range(nx) for j in range(ny)]
    lines += [f'vt {xs[i] / SAND_TILE:.4f} {ys[j] / SAND_TILE:.4f}' for i in range(nx) for j in range(ny)]
    lines += [f'vn {N[i, j, 0]:.4f} {N[i, j, 1]:.4f} {N[i, j, 2]:.4f}'
              for i in range(nx) for j in range(ny)]

    def vid(i, j):
        return i * ny + j + 1

    for i in range(nx - 1):
        for j in range(ny - 1):
            a, b, c, d = vid(i, j), vid(i + 1, j), vid(i + 1, j + 1), vid(i, j + 1)
            lines.append(f'f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}')
            lines.append(f'f {a}/{a}/{a} {c}/{c}/{c} {d}/{d}/{d}')

    with open(obj, 'w') as f:
        f.write('\n'.join(lines) + '\n')

    # Deliberately minimal: Ns/Ks/illum make Assimp synthesise a PBR
    # metallic-roughness material and log a channel-split error. The texture
    # tiles every SAND_TILE metres (vt are world metres / SAND_TILE).
    with open(os.path.join(MODEL, 'meshes', 'ground.mtl'), 'w') as f:
        f.write('newmtl sand\nKd 1.000 1.000 1.000\nd 1.000\nmap_Kd sand.png\n')

    return obj, nx, ny, (nx - 1) * (ny - 1) * 2


# ------------------------------------------------------------------ textures
SAND_TILE = 6.0          # metres per sand texture repeat


def _periodic_noise(n, rng, falloff):
    """Tileable fractal noise in [0, 1]: random phases, 1/f^falloff spectrum."""
    f = np.fft.fftfreq(n)
    F = np.hypot(*np.meshgrid(f, f, indexing='ij'))
    F[0, 0] = 1.0
    spec = (rng.normal(size=(n, n)) + 1j * rng.normal(size=(n, n))) / F ** falloff
    spec[0, 0] = 0.0
    a = np.real(np.fft.ifft2(spec))
    return (a - a.min()) / (a.max() - a.min())


def write_textures():
    """Procedural textures, regenerated with the world (no binary assets):
    sand (warm beige, darker grains, faint wind streaks), rock (grey-brown,
    mottled), cache (weathered painted metal with frame and ribs).
    All stay well clear of the cube colours - saturated red/green/blue and
    near-neutral bright white - so they cannot create false detections."""
    from PIL import Image
    rng = np.random.default_rng(7)
    d = os.path.join(MODEL, 'meshes')
    n = 1024
    big = _periodic_noise(n, rng, 1.6)
    mid = _periodic_noise(n, rng, 1.1)
    grain = rng.random((n, n))
    streak = 0.5 + 0.5 * np.sin(2 * np.pi * (np.arange(n)[:, None] * 9 / n
                                             + 0.15 * np.sin(np.arange(n)[None, :] * 4 * np.pi / n)))
    base = np.array([0.78, 0.69, 0.55])
    shade = 0.86 + 0.16 * big + 0.07 * mid + 0.03 * streak - 0.10 * (grain > 0.985)
    warm = (big - 0.5) * 0.05
    img = np.stack([base[0] * shade + warm, base[1] * shade, base[2] * shade - warm], -1)
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(os.path.join(d, 'sand.png'))

    n = 512
    m1, m2 = _periodic_noise(n, rng, 1.3), _periodic_noise(n, rng, 0.8)
    speck = rng.random((n, n))
    v = 0.30 + 0.20 * m1 + 0.08 * m2 - 0.06 * (speck > 0.97) + 0.05 * (speck < 0.02)
    img = np.stack([v * 1.08, v * 0.98, v * 0.88], -1)
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(os.path.join(d, 'rock.png'))

    n = 512
    w = _periodic_noise(n, rng, 1.2)
    yy, xx = np.mgrid[0:n, 0:n] / n
    rib = 0.5 + 0.5 * np.cos(2 * np.pi * xx * 10)
    frame = (np.minimum.reduce([xx, yy, 1 - xx, 1 - yy]) < 0.05)
    v = 0.92 - 0.10 * rib - 0.22 * frame + 0.12 * (w - 0.5)
    rust = np.clip((w - 0.72) * 3.0, 0, 1)
    img = np.stack([0.60 * v + 0.25 * rust, 0.58 * v + 0.08 * rust, 0.36 * v], -1)
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(os.path.join(d, 'cache.png'))


def write_rock_mesh(i, s):
    """One irregular rock as an OBJ (unit-ish shape scaled to size s): a
    subdivided icosahedron with random radial bumps and a flattened base.
    Vertex normals are written (dartsim crashes without them)."""
    rng = np.random.default_rng(100 + i)
    t = (1 + 5 ** 0.5) / 2
    V = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t),
         (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    V = [np.array(v, float) / np.linalg.norm(v) for v in V]
    F = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
         (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
         (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    for _ in range(3):
        cache, nf = {}, []
        def mid(a, b):
            k = (min(a, b), max(a, b))
            if k not in cache:
                m = V[a] + V[b]
                V.append(m / np.linalg.norm(m)); cache[k] = len(V) - 1
            return cache[k]
        for a, b, c in F:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        F = nf
    P = np.array(V)
    r = np.ones(len(P))
    for _ in range(9):                                   # lumps and dents
        dvec = rng.normal(size=3); dvec /= np.linalg.norm(dvec)
        r += rng.uniform(-0.18, 0.22) * np.exp((P @ dvec - 1) * rng.uniform(4, 10))
    r += 0.03 * rng.normal(size=len(P))                  # surface roughness
    for _ in range(3):                                   # a few flat facets (fractures)
        dvec = rng.normal(size=3); dvec /= np.linalg.norm(dvec)
        lim = rng.uniform(0.75, 0.9)
        proj = P @ dvec * r
        r = np.where(proj > lim, r * lim / np.maximum(proj, 1e-6), r)
    P = P * r[:, None] * np.array([0.5, 0.5 * rng.uniform(0.7, 0.95), 0.5 * rng.uniform(0.55, 0.8)]) * s
    P[:, 2] = np.maximum(P[:, 2], P[:, 2].min() * 0.55)  # flat-ish underside
    N = np.zeros_like(P)
    for a, b, c in F:
        n_ = np.cross(P[b] - P[a], P[c] - P[a]); N[a] += n_; N[b] += n_; N[c] += n_
    N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    U = np.c_[0.5 + np.arctan2(P[:, 1], P[:, 0]) / (2 * np.pi), 0.5 + P[:, 2] / (2 * s)] * 2
    name = f'rock_{i:02d}.obj'
    lines = ['# GENERATED - generate_arch_site_prep.py', 'mtllib rock.mtl', 'usemtl rock']
    lines += [f'v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}' for p in P]
    lines += [f'vt {u[0]:.4f} {u[1]:.4f}' for u in U]
    lines += [f'vn {n_[0]:.4f} {n_[1]:.4f} {n_[2]:.4f}' for n_ in N]
    lines += [f'f {a+1}/{a+1}/{a+1} {b+1}/{b+1}/{b+1} {c+1}/{c+1}/{c+1}' for a, b, c in F]
    with open(os.path.join(MODEL, 'meshes', name), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return name, float(-P[:, 2].min()), np.ptp(P, axis=0)   # mesh, depth below origin, extents


# -------------------------------------------------------------- SDF emitters
def box_model(name, x, y, z, sx, sy, sz, rgba, static=True, collide=True,
              yaw=0.0, albedo=None):
    col = (f'        <collision name="c"><geometry><box><size>'
           f'{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>\n'
           if collide else '')
    pbr = (f"\n            <pbr><metal><albedo_map>model://arch_site_prep/meshes/{albedo}</albedo_map>"
           f"<roughness>0.8</roughness><metalness>0.1</metalness></metal></pbr>" if albedo else '')
    return f"""    <model name="{name}">
      <static>{'true' if static else 'false'}</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
{col}        <visual name="v">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material>
            <ambient>{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} 1</ambient>
            <diffuse>{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} 1</diffuse>{pbr}
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>
"""


def cube_model(name, x, y, rgb):
    """A 100 mm mapping target (rule 11.7.2).

    Sits on the ground with its base at the terrain surface. Colour goes in
    BOTH ambient and diffuse: the gz rgbd_camera renders visuals, and a target
    whose colour depends on incident light is a target whose detection
    threshold changes with where the sun is. Emissive is left off - the point
    is to test a real colour detector, not a beacon.
    """
    z = float(terrain_z(x, y)) + CUBE_SIZE / 2.0
    return f"""    <model name="cube_{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{CUBE_SIZE} {CUBE_SIZE} {CUBE_SIZE}</size></box></geometry></collision>
        <visual name="v">
          <geometry><box><size>{CUBE_SIZE} {CUBE_SIZE} {CUBE_SIZE}</size></box></geometry>
          <material>
            <ambient>{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} 1</ambient>
            <diffuse>{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
    </model>
"""


def rock_model(i, x, y, s):
    """Irregular rock mesh, sunk ~20 % into the sand, random yaw."""
    mesh, below, ext = write_rock_mesh(i, s)
    z = float(terrain_z(x, y)) + below - 0.2 * s * 0.6
    yaw = (i * 2.399) % 6.283
    uri = f'model://arch_site_prep/meshes/{mesh}'
    # Collision: a box inside the rock's extents (cheap for ODE, unlike 60
    # trimeshes). Stones under 10 cm are visual only - the wheels roll over
    # them, the lidar and camera still see them.
    e = ext * 0.85
    col = (f'        <collision name="c"><pose>0 0 {(e[2] / 2 - below * 0.85):.3f} 0 0 0</pose>'
           f'<geometry><box><size>{e[0]:.3f} {e[1]:.3f} {e[2]:.3f}</size></box></geometry></collision>\n'
           if s >= 0.10 else '')
    return f"""    <model name="rock_{i:02d}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}</pose>
      <link name="link">
{col}        <visual name="v"><geometry><mesh><uri>{uri}</uri></mesh></geometry></visual>
      </link>
    </model>
"""


def zone_marker(name, x, y, sx, sy, rgba):
    """Flat coloured patch. Visual only - no collision, so it cannot trip the
    rover or appear as an obstacle in the terrain layer."""
    z = float(terrain_z(x, y)) + 0.008
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><box><size>{sx:.3f} {sy:.3f} 0.004</size></box></geometry>
          <material>
            <ambient>{rgba[0]:.2f} {rgba[1]:.2f} {rgba[2]:.2f} {rgba[3]:.2f}</ambient>
            <diffuse>{rgba[0]:.2f} {rgba[1]:.2f} {rgba[2]:.2f} {rgba[3]:.2f}</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def lander():
    """Lander deck plus the egress ramp of rule 9.5.1: 1.6 m wide, 20 deg.

    Activity 1 of the Site Preparation Task (rule 11.4) is worth 5 points for
    leaving the start gate and descending this ramp, so it is real geometry the
    rover has to drive, not scenery. It also puts a genuine pitch transient
    through FAST-LIO on the very first metres of the run, which is the hardest
    moment for a LIO estimator that has just initialised its gravity vector.
    """
    g = float(terrain_z(DECK_X, DECK_Y))
    parts = []
    # deck
    parts.append(box_model('lander_deck', DECK_X, DECK_Y,
                           g + LANDER_DECK_H - 0.05, DECK_SX, DECK_SY, 0.10,
                           (0.55, 0.55, 0.60)))
    # four legs
    for sx in (-1, 1):
        for sy in (-1, 1):
            lx = DECK_X + sx * (DECK_SX / 2 - 0.15)
            ly = DECK_Y + sy * (DECK_SY / 2 - 0.15)
            parts.append(box_model(
                f'lander_leg_{"p" if sx > 0 else "m"}{"p" if sy > 0 else "m"}',
                lx, ly, g + (LANDER_DECK_H - 0.10) / 2,
                0.10, 0.10, LANDER_DECK_H - 0.10, (0.40, 0.40, 0.45)))
    # ramp: a thin slab pitched down by RAMP_DEG, running from the deck edge
    # out to where it meets the ground.
    th = np.radians(RAMP_DEG)
    length = LANDER_DECK_H / np.sin(th)
    cx = DECK_X + DECK_SX / 2 + (RAMP_RUN / 2.0)
    cz = g + LANDER_DECK_H / 2.0
    parts.append(f"""    <model name="lander_ramp">
      <static>true</static>
      <pose>{cx:.3f} {DECK_Y:.3f} {cz:.3f} 0 {th:.4f} 0</pose>
      <link name="link">
        <collision name="c">
          <geometry><box><size>{length:.3f} {RAMP_W:.3f} 0.05</size></box></geometry>
          <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>
        </collision>
        <visual name="v">
          <geometry><box><size>{length:.3f} {RAMP_W:.3f} 0.05</size></box></geometry>
          <material><ambient>0.50 0.50 0.55 1</ambient><diffuse>0.62 0.62 0.66 1</diffuse></material>
        </visual>
      </link>
    </model>
""")
    return ''.join(parts), g


def main():
    ROCKS.extend(scatter_stones())
    os.makedirs(os.path.join(MODEL, 'meshes'), exist_ok=True)
    for f in os.listdir(os.path.join(MODEL, 'meshes')):          # stale rocks
        if f.startswith('rock_') and f.endswith('.obj'):
            os.remove(os.path.join(MODEL, 'meshes', f))
    write_textures()
    with open(os.path.join(MODEL, 'meshes', 'rock.mtl'), 'w') as f:
        f.write('newmtl rock\nKd 1.000 1.000 1.000\nd 1.000\nmap_Kd rock.png\n')
    # ------------------------------------------------------------- validation
    probs = check_cube_placement() + check_spawn_clear()
    for p in probs:
        print(f'ERROR: {p}')
    flat = flatten_start_area()
    if flat > 0.02:
        print(f'WARNING: start area is not level - terrain varies by {flat:.3f} m '
              f'there. FAST-LIO derives gravity from a stationary, level start.')
    smax, pct = check_slopes()
    print(f'terrain : steepest slope {smax:.1f} deg, {pct:.1f}% of the arena is '
          f'above the planner\'s 20 deg limit')

    vobj, vnx, vny, vtris = make_mesh(VISUAL_RES, 'ground')
    cobj, cnx, cny, ctris = make_mesh(COLLISION_RES, 'ground_collision')
    print(f'visual  : {vnx}x{vny} verts, {vtris} triangles @ {VISUAL_RES * 100:.0f} cm')
    print(f'collide : {cnx}x{cny} verts, {ctris} triangles @ {COLLISION_RES * 100:.0f} cm')

    body = []
    lander_sdf, ground_at_deck = lander()
    body.append(lander_sdf)

    for (x, y, sx, sy, h) in CACHES:
        z = float(terrain_z(x, y)) + h / 2.0
        body.append(box_model(f'cache_{x:.0f}_{y:.0f}'.replace('-', 'm'),
                              x, y, z, sx, sy, h, (1.0, 1.0, 1.0), albedo='cache.png'))

    for i, (x, y, s) in enumerate(ROCKS):
        body.append(rock_model(i, x, y, s))

    for name, (x, y), rgb in CUBES:
        body.append(cube_model(name, x, y, rgb))

    body.append(zone_marker('zone_rock_collection', *ROCK_COLLECTION_ZONE,
                            rgba=(0.85, 0.30, 0.15, 0.55)))
    body.append(zone_marker('zone_paver', *PAVER_ZONE,
                            rgba=(0.20, 0.55, 0.85, 0.55)))
    body.append(zone_marker('zone_start', 0.0, 0.0, 2.0, 2.0,
                            rgba=(0.92, 0.92, 0.92, 0.60)))

    world = f"""<?xml version="1.0"?>
<!-- GENERATED by ARCh/arch_missions/scripts/generate_arch_site_prep.py - do not
     hand-edit; change the constants in that script and re-run.

     ARCh 2027 Site Preparation Task (chapter 11) OUTDOOR arena, built for
     Activity 4 "Exploratory mapping" (rule 11.7, 35 points).

     The real layout is only given at the on-site task briefing, so every
     position here is a plausible instance of the published constraints
     (rules 8.3.1-8.3.4), not the actual course. -->
<sdf version="1.7">
  <world name="arch_site_prep">

    <physics name="default_physics" type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system"            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system"            name="gz::sim::systems::Sensors"/>
    <plugin filename="gz-sim-scene-broadcaster-system"  name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system"      name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-imu-system"                name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system"            name="gz::sim::systems::Contact"/>

    <scene>
      <grid>false</grid>   <!-- no reference grid in the GUI -->
      <!-- Outdoors, unlike the indoor CRATER arena: brighter ambient and a sky
           background. No <sky> element - its shader pulled the whole sensors
           render thread down when the indoor arena used a textured heightmap,
           and a flat background costs nothing for perception. -->
      <ambient>0.62 0.62 0.60 1</ambient>
      <background>0.55 0.62 0.72 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>0.95 0.93 0.88 1</diffuse>
      <specular>0.20 0.20 0.20 1</specular>
      <!-- Low-ish sun: long shadows across the sand, which is the hard case
           for colour-threshold cube detection. -->
      <direction>-0.45 0.35 -0.82</direction>
      <attenuation><range>100</range><constant>0.9</constant><linear>0.005</linear></attenuation>
    </light>

    <!-- Sand: an explicit OBJ mesh in arena coordinates. Craters, dunes and
         the embankment are REAL geometry, which matters twice over - the GPU
         lidar renders visuals, so a feature missing from the visual is
         invisible to perception, and collision needs it for the rover to be
         physically affected.
         Friction is for dry fine-grained sand (rule 8.3.1), not hard ground. -->
    <model name="ground">
      <static>true</static>
      <pose>0 0 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <mesh><uri>model://arch_site_prep/meshes/ground_collision.obj</uri></mesh>
          </geometry>
          <surface>
            <friction>
              <ode><mu>0.65</mu><mu2>0.60</mu2><slip1>0.02</slip1><slip2>0.02</slip2></ode>
            </friction>
            <contact><ode><kp>2e6</kp><kd>10</kd><max_vel>0.05</max_vel><min_depth>0.002</min_depth></ode></contact>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <mesh><uri>model://arch_site_prep/meshes/ground.obj</uri></mesh>
          </geometry>
        </visual>
      </link>
    </model>

{''.join(body)}
  </world>
</sdf>
"""
    os.makedirs(WORLDS, exist_ok=True)
    out = os.path.join(WORLDS, 'arch_site_prep.sdf')
    with open(out, 'w') as f:
        f.write(world)

    # Ground truth for the mapping activity, in the START-AREA frame that rule
    # 11.7.3 asks results to be reported in. Scoring reads this, so it is
    # emitted by the same script that places the cubes - there is no second
    # copy of the numbers to drift out of sync.
    gt = os.path.join(WORLDS, 'arch_site_prep_ground_truth.yaml')
    with open(gt, 'w') as f:
        f.write('# GENERATED by generate_arch_site_prep.py - ground truth for\n'
                '# ARCh rule 11.7.4 scoring: 5 points per cube within 300 mm of\n'
                '# these values, 2 points within 600 mm.\n'
                '# Frame: origin at the centre of the start area, +X into the arena.\n'
                'cubes:\n')
        for name, (x, y), _rgb in CUBES:
            z = float(terrain_z(x, y)) + CUBE_SIZE / 2.0
            f.write(f'  {name}: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}\n')
        f.write(f'tolerance_full_m: 0.300\ntolerance_partial_m: 0.600\n')

    spawn_z = ground_at_deck + LANDER_DECK_H + 0.02
    print(f'world   : {out}')
    print(f'truth   : {gt}')
    print(f'          {LEN_X:.0f} x {LEN_Y:.0f} m, {len(ROCKS)} rocks, '
          f'{len(CRATERS)} craters, {len(CACHES)} caches, {len(CUBES)} cubes')
    print(f'          x {X_MIN:.1f}..{X_MAX:.1f}   y {Y_MIN:.1f}..{Y_MAX:.1f}')
    print()
    print('spawn ON THE LANDER (Activity 1, rule 11.4 - descend the ramp):')
    print(f'          spawn_x:={DECK_X:.2f} spawn_y:={DECK_Y:.2f} '
          f'spawn_z:={spawn_z:.3f} spawn_yaw:=0.0')
    print('spawn ON THE GROUND (skip the ramp, for pure mapping tests):')
    print(f'          spawn_x:=0.0 spawn_y:=0.0 spawn_z:={terrain_z(0.0, 0.0) + 0.02:.3f} '
          f'spawn_yaw:=0.0')
    print()
    print('cube ground truth (start-area frame):')
    for name, (x, y), _rgb in CUBES:
        d = float(np.hypot(x, y))
        print(f'          {name:6s} ({x:6.2f}, {y:6.2f})   {d:5.2f} m from start')
    if probs:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
