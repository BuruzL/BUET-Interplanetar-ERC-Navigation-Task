#!/usr/bin/env python3
"""Generate the ARCh Excavation & Autonomy (Task 12) CRATER arena.

Emits an OBJ floor mesh (so craters are real depressions, not decals) and an
SDF world with walls, zone markings, rocks and craters.

WHY A GENERATOR: rule 12.4.3 says the detailed schematic is only handed out at
on-site registration, and the participant handbook lands a month before the
event. Zone extents here are therefore a PLACEHOLDER consistent with the rules,
not the real course. Edit the constants below and re-run.

KNOWN AMBIGUITY IN THE RULES: 12.4.1 places the starting zone *within* the RAZ
and says RAZ and BCZ are separated by the OZ, but 12.7.1 says to "move through
the designated OZ to the designated RAZ". Those cannot both hold. This layout
follows the activity *sequence* (start -> cross OZ -> RAZ -> excavate -> back
to BCZ -> deposit), the only reading under which activities 1-4 are coherent.
Confirm with the organisers before trusting it.

Arena geometry (rule 8.4.1: "no smaller than 4 m x 10 m"):
    long axis  = X (direction of travel), 10 m
    short axis = Y (width),                4 m
Obstacles (rule 8.4.3): rocks up to 40 cm; craters up to 40 cm in depth or width.
"""
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.normpath(os.path.join(HERE, '..', 'models', 'arch_indoor'))
WORLDS = os.path.normpath(os.path.join(HERE, '..', 'worlds'))

# ── arena ───────────────────────────────────────────────────────────────────
LEN_X, LEN_Y = 10.0, 4.0        # m
WALL_H, WALL_T = 1.0, 0.05      # wall height / thickness (m)

# Zones as (x_min, x_max) spans across the full width.
ZONES = {
    'BCZ': (0.0, 3.0),          # berm construction, contains the start square
    'OZ':  (3.0, 6.5),          # obstacle zone
    'RAZ': (6.5, 10.0),         # regolith acquisition
}
START = (0.25, 1.75, -0.75, 0.75)   # x_min, x_max, y_min, y_max of start square
# The designated Berm Construction Zone itself (rule 12.10.2): 2 m long, 0.7 m
# wide, outlined by red-and-white striped sticks buried upright. It sits beside
# the start square on the start side of the arena, so the rover dumps into it
# from the side without driving over the berm. (ZONES['BCZ'] above is the
# whole start-side strip.)
BCZ_MARK = (0.15, 2.15, 1.15, 1.85)  # x_min, x_max, y_min, y_max
STICK_R, STICK_H, STICK_BANDS = 0.015, 0.50, 5

# ── floor mesh ──────────────────────────────────────────────────────────────
# Grid spacing of the floor mesh. At 0.08 m the smallest crater (0.12 m radius)
# spanned only ~3 cells and the deepest reached -0.368 m instead of -0.400,
# because no grid point landed near its centre - too coarse for the terrain
# layer's step/roughness to register it as a hazard. 0.04 m gives ~50k
# triangles, resolves a 0.12 m crater across ~6 cells, and is still light
# enough for mesh collision against four cylinder wheels.
VISUAL_RES = 0.04
# The COLLISION mesh is deliberately coarser than the visual one. At 4 cm the
# collision mesh is 50k triangles and the real-time factor collapsed from 0.64
# (heightmap collision) to 0.13 - dartsim's mesh collision is far more
# expensive than its specialised heightmap path. 10 cm gives ~8k triangles and
# still carries every crater, while the lidar keeps the fine visual mesh, and
# the GPU lidar renders VISUALS so perception loses nothing.
COLLISION_RES = 0.10

# Obstacles form a SLALOM: each cluster blocks one side so a continuous
# S-shaped route exists. This is not cosmetic. The planner must keep the robot
# CENTRE at least the inscribed radius (0.369 m) from anything lethal, and the
# walls already consume 0.369 m of the 4 m width on each side. An earlier
# scattered layout left only 0.16 m of centre freedom at x=4.2 - effectively
# impassable - and the rover stalled mid-zone with "Start occupied" and no
# route out. check_passable() below verifies the corridor at generation time.
#
# craters: (x, y, radius, depth) - rule 8.4.3.2 caps both at 0.40 m
CRATERS = [
    (4.1, 1.35, 0.20, 0.25),
    (5.1, -1.30, 0.18, 0.30),
    (6.0, 0.75, 0.20, 0.40),     # at the 40 cm depth limit
    (3.9, -1.60, 0.15, 0.18),
]
# rocks: (x, y, size) - rule 8.4.3.1 caps at 40 cm
ROCKS = [
    (3.6, 1.05, 0.35), (3.6, 1.60, 0.25),      # block LEFT  -> pass right
    (4.7, -1.05, 0.30), (4.7, -1.55, 0.22),    # block RIGHT -> pass left
    (5.7, 1.00, 0.40), (5.7, 1.55, 0.20),      # block LEFT  -> pass right
    (6.2, -1.30, 0.18),
]

# Robot inscribed radius, from the nav2 footprint. Used only by the
# passability check; keep it in step with nav2_params_terrain.yaml.
# Effective radius nav2 collision-checks against: the CIRCULAR robot_radius
# (0.6636 m with the rover's measured dimensions) plus footprint_padding 0.03.
# Keep in step with nav2_params_terrain.yaml, or check_passable() will bless a gap the
# planner refuses.
INSCRIBED_RADIUS = 0.6936

# ---------------------------------------------------------------- AprilTags
# Rule 12.4.3: the organisers' schematic gives "the location and nature of
# AprilTags included on arena walls to aid in navigation". We do not know the
# real layout until on-site registration, so this is a plausible stand-in whose
# only job is to exercise the pipeline.
#
# (id, x, y, z, yaw_deg). yaw is the direction the tag's FACE points, in arena
# coordinates - the mesh is built facing +X, so yaw 0 faces +x, 90 faces +y,
# 180 faces -x, 270 faces -y. Tags therefore always face INTO the arena.
#
# Placement is chosen so at least two tags are visible from the start square
# WITHOUT moving, because rule 12.5.2.3 only permits setup before first motion:
# an alignment that needs the rover to drive around hunting for a tag has
# already entered the hands-off phase misaligned.
TAG_PLATE = 0.45           # physical plate width, from generate_apriltag_models.py
# 0.25 m, not 0.20. At 0.20 m the nearest startup tag came out 28 px across
# in the camera, and tag36h11 needs roughly 30 px to decode reliably - i.e. the
# alignment would have been a coin flip. The REAL tag size is set by the
# organisers and is unknown until registration (rule 12.4.3 says the schematic
# gives the tags' "nature"); this is the one constant to change when it arrives.
TAG_SIZE = 0.30             # BLACK BORDER outer edge - what the detector needs
TAG_Z = 0.45                # centre height; camera sits at ~0.28 m
TAG_INSET = 0.012           # keep the plate off the wall face to avoid z-fighting

# (id, x, y, z, yaw_deg, tag_size_m). Sizes differ PER TAG, which the detector
# supports through its `tag.sizes` list, because the two roles need different
# tags and a single size cannot serve both:
#
#   END-WALL tags are seen HEAD-ON (good incidence, good pose) but from up to
#   9 m away, so they must be LARGE to survive the range. These are the ones
#   the rover acquires first.
#
#   SIDE-WALL tags are close but, for a forward-facing camera, unavoidably
#   oblique: bearing + incidence is always about 90 deg for a tag flat on a
#   side wall, so pulling one into a +/-55 deg field of view tilts it at least
#   35 deg away. They are for opportunistic correction while driving past, not
#   for acquisition, and 0.30 m is enough for that.
#
# The first attempt used one 0.25 m size everywhere and detected nothing: the
# side tags came out 22 px wide (need ~30) and the end tags 16 px. Both failed
# for opposite reasons, which is exactly why one size cannot work.
APRILTAGS = [
    (0,  LEN_X - TAG_INSET,  0.95, TAG_Z, 180.0, 0.75),  # east wall, ACQUISITION
    (1,  LEN_X - TAG_INSET, -0.95, TAG_Z, 180.0, 0.75),  # east wall, ACQUISITION
    (2,  2.80,  LEN_Y / 2 - TAG_INSET, TAG_Z, 270.0, 0.30),
    (3,  2.80, -LEN_Y / 2 + TAG_INSET, TAG_Z,  90.0, 0.30),
    (4,  7.00,  LEN_Y / 2 - TAG_INSET, TAG_Z, 270.0, 0.30),
    (5,  7.00, -LEN_Y / 2 + TAG_INSET, TAG_Z,  90.0, 0.30),
    (6,  TAG_INSET,  1.20, TAG_Z,   0.0, 0.45),          # west wall, seen on the
    (7,  TAG_INSET, -1.20, TAG_Z,   0.0, 0.45),          # return leg to the BCZ
]

# ZED 2i horizontal field of view, and the resolution the simulated camera is
# configured at. Used only by check_tag_visibility().
CAM_HFOV_DEG = 110.0
CAM_WIDTH_PX = 1280
TAG_MIN_PX = 30             # below ~30 px across, tag36h11 decoding is unreliable


def check_passable():
    """Verify a legal route exists for the robot CENTRE through the OZ.

    Reproduces the planner's constraint offline so a bad obstacle layout is
    caught here rather than as a rover stuck mid-arena.
    """
    ys = np.arange(-LEN_Y / 2.0, LEN_Y / 2.0, 0.02)
    xs = np.arange(ZONES['OZ'][0] - 0.1, ZONES['OZ'][1] + 0.1, 0.05)
    worst, worst_x = 1e9, None
    for x in xs:
        blocked = np.abs(ys) > (LEN_Y / 2.0 - INSCRIBED_RADIUS)   # wall inflation
        for (ox, oy, sz) in ROCKS:
            blocked |= np.hypot(x - ox, ys - oy) < (sz / 2 + INSCRIBED_RADIUS)
        for (ox, oy, r, _d) in CRATERS:
            blocked |= np.hypot(x - ox, ys - oy) < (r + INSCRIBED_RADIUS)
        free = ~blocked
        best = cur = 0
        for v in free:
            cur = cur + 1 if v else 0
            best = max(best, cur)
        if best * 0.02 < worst:
            worst, worst_x = best * 0.02, x
    return worst, worst_x


def check_tag_visibility(rx=1.0, ry=0.0, ryaw=0.0):
    """Which tags can the rover see from the start square, without moving?

    Two independent limits decide this, and both have bitten before:
      * BEARING - the tag must be inside the camera's horizontal field of view,
        and a tag near the edge is so foreshortened that its pose is poor even
        when it does decode.
      * RANGE - a tag needs roughly TAG_MIN_PX pixels across to decode. That is
        a function of resolution, so the answer differs between the simulated
        camera and the real one. At 640x360 the limit is about 2.2 m; at
        1280x720 it is about 4.4 m for a 0.20 m tag. Tuning against the
        low-resolution camera and assuming it transfers is a trap.
    """
    deg_per_px = CAM_HFOV_DEG / CAM_WIDTH_PX
    # A tag of size s at range d subtends about degrees(s/d). Solve that for
    # the range at which it shrinks to TAG_MIN_PX pixels.
    max_range = max(t[5] for t in APRILTAGS) / math.radians(
        TAG_MIN_PX * deg_per_px)
    # Focal length in pixels follows from the field of view, and the tag's
    # apparent size follows from that. Reported so the marginal case is caught
    # by the generator instead of by a silent detection failure at runtime.
    fx = (CAM_WIDTH_PX / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0))
    visible = []
    for (tid, tx, ty, _tz, tyaw, tsz) in APRILTAGS:
        dx, dy = tx - rx, ty - ry
        rng = math.hypot(dx, dy)
        bearing = math.degrees(math.atan2(dy, dx)) - math.degrees(ryaw)
        bearing = (bearing + 180.0) % 360.0 - 180.0
        # is the rover in front of the tag's face at all?
        face = math.radians(tyaw)
        facing = (dx * -math.cos(face) + dy * -math.sin(face)) > 0
        # INCIDENCE is what the range test missed, and it is the thing that
        # actually decides detection. For a tag lying flat on a side wall seen
        # by a forward-facing camera, bearing + incidence is always about
        # 90 deg: pulling the tag into the field of view necessarily tilts it
        # away. A tag at 51 deg incidence is foreshortened to 62% of its width,
        # and the FIRST attempt at this placement put tags at x=3.5, giving
        # 35 px tall but only 22 px WIDE - well under the ~30 px tag36h11
        # needs. The detector found nothing and published empty arrays, which
        # is indistinguishable from a wiring fault until you look at a frame.
        incidence = math.degrees(math.acos(max(-1.0, min(1.0, abs(
            (-dx * math.cos(face) - dy * math.sin(face)) / max(rng, 1e-9))))))
        px_tall = fx * tsz / rng
        px_wide = px_tall * math.cos(math.radians(incidence))
        ok = (abs(bearing) <= CAM_HFOV_DEG / 2 and rng <= max_range
              and facing and px_wide >= TAG_MIN_PX)
        if ok:
            visible.append((tid, rng, bearing, incidence, px_wide, tsz))
    return visible, max_range


def make_mesh(res, name):
    """Floor as an explicit OBJ mesh in ARENA coordinates.

    A heightmap was tried first and abandoned: Gazebo's mapping from image
    rows/columns to world X/Y did not match the generator's, so the raised
    floor came out transposed relative to the walls (the plateau sat diagonally
    offset and the zone markers landed off it). A heightmap must also be square
    while the arena is 10 x 4, which spilled soil past the walls and needed a
    moat to hide. An explicit mesh has none of those problems: vertices are
    written directly in arena coordinates, so the extent matches the walls
    exactly and craters land where the constants say.
    """
    nx = int(round(LEN_X / res)) + 1
    ny = int(round(LEN_Y / res)) + 1
    xs = np.linspace(0.0, LEN_X, nx)
    ys = np.linspace(-LEN_Y / 2.0, LEN_Y / 2.0, ny)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    Z = np.zeros_like(X)
    for (ox, oy, r, d) in CRATERS:
        rr = np.hypot(X - ox, Y - oy)
        inside = rr < r
        # smooth bowl: full depth at the centre, tapering to the rim
        Z[inside] -= d * (1.0 - (rr[inside] / r) ** 2)

    os.makedirs(os.path.join(MODEL, 'meshes'), exist_ok=True)
    obj = os.path.join(MODEL, 'meshes', f'{name}.obj')
    mtl = os.path.join(MODEL, 'meshes', 'arena_floor.mtl')

    # Vertex normals are MANDATORY for mesh collision. Without them dartsim
    # logs "submesh does not have a normal count [0] that matches its vertex
    # count [150000]. This submesh will be ignored!" and then SEGFAULTS inside
    # OdeMesh::fillArrays, taking the whole of Gazebo down with it.
    # For a height field z = f(x, y) the surface normal is (-dz/dx, -dz/dy, 1).
    dzdx, dzdy = np.gradient(Z, xs, ys)
    N = np.stack([-dzdx, -dzdy, np.ones_like(Z)], axis=-1)
    N /= np.linalg.norm(N, axis=-1, keepdims=True)

    with open(obj, 'w') as f:
        f.write('# GENERATED - see ARCh/arch_missions/scripts/generate_arch_indoor.py\n')
        f.write('mtllib arena_floor.mtl\nusemtl regolith\n')
        for i in range(nx):
            for j in range(ny):
                f.write(f'v {X[i, j]:.4f} {Y[i, j]:.4f} {Z[i, j]:.4f}\n')
        # one texture repeat per metre so the grain does not look stretched
        for i in range(nx):
            for j in range(ny):
                f.write(f'vt {xs[i]:.4f} {ys[j]:.4f}\n')
        for i in range(nx):
            for j in range(ny):
                f.write(f'vn {N[i, j, 0]:.4f} {N[i, j, 1]:.4f} {N[i, j, 2]:.4f}\n')

        def vid(i, j):
            return i * ny + j + 1
        for i in range(nx - 1):
            for j in range(ny - 1):
                a, b, c, d_ = vid(i, j), vid(i + 1, j), vid(i + 1, j + 1), vid(i, j + 1)
                f.write(f'f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n')
                f.write(f'f {a}/{a}/{a} {c}/{c}/{c} {d_}/{d_}/{d_}\n')

    with open(mtl, 'w') as f:
        # Deliberately minimal: Ns/Ks/illum make Assimp synthesise a PBR
        # metallic-roughness material and log a channel-split error.
        f.write('newmtl regolith\nKd 1.000 1.000 1.000\nd 1.000\n'
                'map_Kd ../dem/regolith_diffuse.png\n')

    tris = (nx - 1) * (ny - 1) * 2
    return obj, nx, ny, tris


def wall(name, x, y, sx, sy):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {WALL_H / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {WALL_H:.3f}</size></box></geometry></collision>
        <visual name="v">
          <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_H:.3f}</size></box></geometry>
          <material>
            <ambient>0.30 0.30 0.32 1</ambient>
            <diffuse>0.45 0.45 0.48 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def striped_stick(name, x, y):
    """Rule 12.10.2 marker: a red-and-white striped stick, buried upright."""
    band = STICK_H / STICK_BANDS
    links = []
    for i in range(STICK_BANDS):
        col = '0.85 0.08 0.08 1' if i % 2 == 0 else '0.95 0.95 0.95 1'
        links.append(f"""        <visual name="b{i}">
          <pose>0 0 {band * (i + 0.5):.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{STICK_R}</radius><length>{band:.3f}</length></cylinder></geometry>
          <material><ambient>{col}</ambient><diffuse>{col}</diffuse></material>
        </visual>""")
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 0</pose>
      <link name="link">
        <collision name="c">
          <pose>0 0 {STICK_H / 2:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{STICK_R}</radius><length>{STICK_H}</length></cylinder></geometry>
        </collision>
{chr(10).join(links)}
      </link>
    </model>
"""


def zone_patch(name, x0, x1, rgba, z=0.004):
    """Thin coloured slab marking a zone. Visual only, no collision, so it
    cannot trip the rover or register as an obstacle in the terrain layer."""
    cx = (x0 + x1) / 2.0
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} 0 {z:.4f} 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><box><size>{x1 - x0:.3f} {LEN_Y:.3f} 0.002</size></box></geometry>
          <material>
            <ambient>{rgba[0]:.2f} {rgba[1]:.2f} {rgba[2]:.2f} {rgba[3]:.2f}</ambient>
            <diffuse>{rgba[0]:.2f} {rgba[1]:.2f} {rgba[2]:.2f} {rgba[3]:.2f}</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def rock(i, x, y, s):
    return f"""    <model name="rock_{i:02d}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {s * 0.32:.3f} {0.1 * i % 0.4:.2f} {0.07 * i % 0.3:.2f} {0.7 * i % 3.14:.2f}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{s:.3f} {s * 0.85:.3f} {s * 0.7:.3f}</size></box></geometry></collision>
        <visual name="v">
          <geometry><box><size>{s:.3f} {s * 0.85:.3f} {s * 0.7:.3f}</size></box></geometry>
          <material>
            <ambient>0.28 0.26 0.24 1</ambient>
            <diffuse>0.38 0.35 0.32 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def apriltag_plate(tid, x, y, z, yaw_deg, size):
    """One tag plate on a wall. Visual only, deliberately no collision.

    A printed tag is paper on a wall - it should not be a physics object. The
    GPU lidar renders VISUALS, so the tag still shows up in the point cloud
    exactly as a flat patch on the wall would, and the wall behind it already
    provides the collision geometry.
    """
    # One mesh per id, SCALED here, rather than a separate mesh and texture per
    # size. scale 1.0 is the TAG_SIZE the generator built.
    sc = size / TAG_SIZE
    return f"""    <model name="apriltag_{tid}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {math.radians(yaw_deg):.6f}</pose>
      <link name="link">
        <visual name="v">
          <geometry>
            <mesh>
              <uri>model://apriltags/meshes/tag{tid}.obj</uri>
              <scale>{sc:.5f} {sc:.5f} {sc:.5f}</scale>
            </mesh>
          </geometry>
          <!-- The material is given HERE rather than left to the OBJ's .mtl,
               because the tag has to be SELF-LIT.
               Measured with plain diffuse lighting: the tag's white cells
               rendered at grey level 106 and the surrounding wall at 88 - an
               18-level difference - because the arena is deliberately dimly
               lit and the simulated camera has FIXED exposure. A real ZED 2i
               auto-exposes and would lift that to near white; gz does not.
               AprilTag's quad detector needs a black square framed by a
               clearly lighter margin, so with white-at-106 against wall-at-88
               it found nothing at all: /detections published empty arrays
               every frame, which looks exactly like a wiring fault. The same
               texture fed to the same detector directly gave 116 detections
               with decision margin 238, which is how the render was isolated
               as the cause.
               emissive_map makes the plate glow with its own pattern - black
               stays black, white goes to full white - so detection no longer
               depends on where the sun happens to be. -->
          <material>
            <ambient>1 1 1 1</ambient>
            <diffuse>1 1 1 1</diffuse>
            <specular>0 0 0 1</specular>
            <pbr>
              <metal>
                <albedo_map>model://apriltags/materials/textures/tag{tid}_plate.png</albedo_map>
                <emissive_map>model://apriltags/materials/textures/tag{tid}_plate.png</emissive_map>
                <metalness>0.0</metalness>
                <roughness>1.0</roughness>
              </metal>
            </pbr>
          </material>
        </visual>
      </link>
    </model>
"""


def write_tag_config(path):
    """Emit arena_tags.yaml from the SAME constants that place the tags.

    Deliberately generated rather than hand-maintained. The alternative - a
    world file and a config file holding the same numbers - drifts apart
    silently, and the failure mode is the worst kind: the localiser reports a
    confident pose that is simply wrong, because it believes a tag is somewhere
    it is not. On the real arena these numbers come from the organisers'
    schematic instead, and this file is where they get typed in.
    """
    with open(path, 'w') as f:
        f.write('# GENERATED by generate_arch_indoor.py - do not hand-edit for\n'
                '# SIMULATION. On the real arena, replace this file with the\n'
                '# numbers from the ARCh schematic (rule 12.4.3) and leave the\n'
                '# generator alone.\n'
                '#\n'
                '# Frame "arena": origin at the arena corner, +x down the long\n'
                '# axis, +y left. This is the frame Task 12 is scored in.\n'
                '# Both nodes read THIS file, so the tag size cannot drift\n'
                '# between the detector and the localiser. It used to live in\n'
                '# the launch file as well, which is exactly the kind of\n'
                '# duplication that silently disagrees later.\n'
                'apriltag_node:\n'
                '  ros__parameters:\n'
                '    image_transport: raw\n'
                # "36h11", NOT "tag36h11". apriltag_ros throws
                # "Unsupported tag family: tag36h11" and aborts on the prefixed
                # form; see /opt/ros/jazzy/share/apriltag_ros/cfg/tags_36h11.yaml.
                '    family: 36h11\n')
        f.write(f'    size: {TAG_SIZE}'
                f'          # default; per-tag sizes below override it\n')
        f.write('    max_hamming: 0\n'
                '    pose_estimation_method: "pnp"\n'
                '    detector:\n'
                '      threads: 2\n'
                '      decimate: 1.0      # full resolution; needed at this tag size\n'
                '      blur: 0.0\n'
                '      refine: true       # the key is "refine", not "refine-edges"\n'
                '      sharpening: 0.25\n'
                '    # Frame names are given EXPLICITLY rather than left to the\n'
                '    # detector default, so the localiser looks up a name we chose.\n'
                '    tag:\n')
        f.write(f'      ids: {[t[0] for t in APRILTAGS]}\n')
        f.write(f'      frames: {["tag_%d" % t[0] for t in APRILTAGS]}\n'.replace("'", '"'))
        f.write(f'      sizes: {[t[5] for t in APRILTAGS]}\n')
        f.write('\n'
                'apriltag_localizer:\n'
                '  ros__parameters:\n')
        f.write('    # Nominal only; the detector uses the per-tag sizes above.\n')
        f.write(f'    tag_size: {TAG_SIZE}\n')
        f.write('    tag_family: tag36h11\n')
        f.write('    arena_frame: arena\n')
        f.write('    # Parent of the published transform: map (SC-PGO loop closure on, the\n')
        f.write('    # default everywhere); odom only with loop_closure:=false.\n')
        f.write('    world_frame: map\n')
        f.write('    # 12.0, not 5.0. The ACQUISITION tags are on the far wall at\n')
        f.write('    # about 9 m by design - that is the whole point of making them\n')
        f.write('    # large - so a 5 m limit rejected exactly the tags meant to be\n')
        f.write('    # used first (measured: 1155 rejections as "too_far").\n')
        f.write('    max_range: 12.0\n')
        f.write('    max_incidence_deg: 60.0\n')
        f.write('    max_hamming: 0\n')
        f.write('    min_decision_margin: 30.0\n')
        f.write(f'    tag_ids: {[t[0] for t in APRILTAGS]}\n')
        for (tid, x, y, z, yaw, _sz) in APRILTAGS:
            f.write(f'    tag_{tid}: [{x:.4f}, {y:.4f}, {z:.4f}, {yaw:.1f}]'
                    f'   # x, y, z, yaw_deg of the tag FACE in the arena frame\n')


def main():
    worst, wx = check_passable()
    if worst < 0.40:
        print(f"WARNING: obstacle zone is barely passable - only {worst:.2f} m of "
              f"freedom for the robot centre at x={wx:.2f}. The planner needs the "
              f"centre >= {INSCRIBED_RADIUS} m from anything lethal; widen the gaps.")
    else:
        print(f"passable: {worst:.2f} m of centre freedom at the tightest point "
              f"(x={wx:.2f})")

    vobj, vnx, vny, vtris = make_mesh(VISUAL_RES, 'arena_floor')
    cobj, cnx, cny, ctris = make_mesh(COLLISION_RES, 'arena_floor_collision')
    print(f"visual   : {vnx}x{vny} verts, {vtris} triangles @ {VISUAL_RES * 100:.0f} cm")
    print(f"collision: {cnx}x{cny} verts, {ctris} triangles @ {COLLISION_RES * 100:.0f} cm")

    body = []
    # perimeter walls, offset half a thickness outside the nominal arena
    body.append(wall('wall_x_min', -WALL_T / 2, 0, WALL_T, LEN_Y + 2 * WALL_T))
    body.append(wall('wall_x_max', LEN_X + WALL_T / 2, 0, WALL_T, LEN_Y + 2 * WALL_T))
    body.append(wall('wall_y_min', LEN_X / 2, -(LEN_Y / 2 + WALL_T / 2), LEN_X, WALL_T))
    body.append(wall('wall_y_max', LEN_X / 2, (LEN_Y / 2 + WALL_T / 2), LEN_X, WALL_T))
    # zone markings
    body.append(zone_patch('zone_start_side', *ZONES['BCZ'], rgba=(0.55, 0.55, 0.60, 0.35)))
    body.append(zone_patch('zone_OZ', *ZONES['OZ'], rgba=(0.75, 0.55, 0.10, 0.45)))
    body.append(zone_patch('zone_RAZ', *ZONES['RAZ'], rgba=(0.20, 0.65, 0.25, 0.55)))
    # start square, drawn just above the BCZ patch
    sx0, sx1, sy0, sy1 = START
    body.append(f"""    <model name="zone_START">
      <static>true</static>
      <pose>{(sx0 + sx1) / 2:.3f} {(sy0 + sy1) / 2:.3f} 0.006 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><box><size>{sx1 - sx0:.3f} {sy1 - sy0:.3f} 0.002</size></box></geometry>
          <material><ambient>0.9 0.9 0.9 0.8</ambient><diffuse>0.95 0.95 0.95 0.8</diffuse></material>
        </visual>
      </link>
    </model>
""")
    # the designated BCZ (rule 12.10.2): blue patch + striped sticks at its
    # corners and the middle of its long sides
    bx0, bx1, by0, by1 = BCZ_MARK
    body.append(f"""    <model name="zone_BCZ">
      <static>true</static>
      <pose>{(bx0 + bx1) / 2:.3f} {(by0 + by1) / 2:.3f} 0.006 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><box><size>{bx1 - bx0:.3f} {by1 - by0:.3f} 0.002</size></box></geometry>
          <material><ambient>0.15 0.35 0.75 0.7</ambient><diffuse>0.15 0.35 0.80 0.7</diffuse></material>
        </visual>
      </link>
    </model>
""")
    for j, (sx, sy) in enumerate([(bx0, by0), (bx1, by0), (bx0, by1), (bx1, by1),
                                  ((bx0 + bx1) / 2, by0), ((bx0 + bx1) / 2, by1)]):
        body.append(striped_stick(f'bcz_stick_{j}', sx, sy))
    for i, (x, y, s) in enumerate(ROCKS):
        body.append(rock(i, x, y, s))
    for (tid, tx, ty, tz, tyaw, tsz) in APRILTAGS:
        body.append(apriltag_plate(tid, tx, ty, tz, tyaw, tsz))

    half_y = LEN_Y / 2.0
    world = f"""<?xml version="1.0"?>
<!-- GENERATED by ARCh/arch_missions/scripts/generate_arch_indoor.py - do not
     hand-edit; change the constants in that script and re-run.

     ARCh 2027 Task 12 (Excavation & Autonomy) arena, per rules 8.4 and 12.4.
     Zone extents are a PLACEHOLDER: the real schematic is only released at
     on-site registration (rule 12.4.3). See the script docstring for the
     rules ambiguity about where the start square sits. -->
<sdf version="1.7">
  <world name="arch_indoor">

    <physics name="default_physics" type="ode">
      <!-- 2 ms rather than 1 ms: the arena is small and the rover slow, and
           the sim is CPU bound. Halves contact solves for no practical loss. -->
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
      <!-- Indoor facility: dim ambient, dark background, no sky. -->
      <!-- 0.6, up from 0.45: the rendered frame previously maxed out at grey
           level 138 of 255, i.e. the simulated camera saw a permanently
           underexposed scene where a real auto-exposing ZED would not. -->
      <ambient>0.60 0.60 0.60 1</ambient>
      <background>0.12 0.12 0.14 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="overhead">
      <cast_shadows>true</cast_shadows>
      <pose>{LEN_X / 2:.2f} 0 6 0 0 0</pose>
      <diffuse>0.85 0.85 0.82 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.2 0.15 -0.95</direction>
      <attenuation><range>40</range><constant>0.9</constant><linear>0.01</linear></attenuation>
    </light>

    <!-- Regolith floor: an explicit OBJ mesh in arena coordinates, covering
         exactly 0..{LEN_X} m in x and +/-{half_y} m in y so it lines up with the
         walls. Craters are real geometry in the mesh, which matters twice
         over: the GPU lidar renders VISUALS, so a crater invisible to the
         visual is invisible to perception, and collision needs the depression
         for the rover to actually be endangered by it.
         Friction is set for loose ExM-1P simulant rather than the mu=1.0 of
         hard ground (rule 8.4.2 - coarse simulant, 275 um median). -->
    <model name="arena_floor">
      <static>true</static>
      <pose>0 0 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <mesh><uri>model://arch_indoor/meshes/arena_floor_collision.obj</uri></mesh>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>0.65</mu>
                <mu2>0.60</mu2>
                <slip1>0.02</slip1>
                <slip2>0.02</slip2>
              </ode>
            </friction>
            <contact><ode><kp>2e6</kp><kd>10</kd><max_vel>0.05</max_vel><min_depth>0.002</min_depth></ode></contact>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <mesh><uri>model://arch_indoor/meshes/arena_floor.obj</uri></mesh>
          </geometry>
        </visual>
      </link>
    </model>

{''.join(body)}
  </world>
</sdf>
"""
    os.makedirs(WORLDS, exist_ok=True)
    out = os.path.join(WORLDS, 'arch_indoor.sdf')
    with open(out, 'w') as f:
        f.write(world)
    print(f"world: {out}")
    print(f"       {LEN_X} x {LEN_Y} m, {len(ROCKS)} rocks, {len(CRATERS)} craters")
    print("       zones: " + ", ".join(f"{k} x={v[0]}..{v[1]}" for k, v in ZONES.items()))
    print(f"       start square x={START[0]}..{START[1]} y={START[2]}..{START[3]}")

    cfg = os.path.normpath(os.path.join(HERE, '..', 'config', 'arena_tags.yaml'))
    write_tag_config(cfg)
    spawn_x = (START[0] + START[1]) / 2
    vis, max_range = check_tag_visibility(spawn_x, 0.0, 0.0)
    print(f"       {len(APRILTAGS)} AprilTags, {TAG_SIZE} m tag on a "
          f"{TAG_PLATE} m plate at z={TAG_Z}")
    print(f"       tag config: {cfg}")
    print(f"       detectable to {max_range:.2f} m at {CAM_WIDTH_PX} px / "
          f"{CAM_HFOV_DEG:.0f} deg")
    if vis:
        print("       visible from the start square WITHOUT moving "
              "(rule 12.5.2.3 allows setup only before first motion):")
        for tid, rng, brg, inc, pxw, tsz in vis:
            flag = '' if pxw >= TAG_MIN_PX + 5 else '   <-- MARGINAL'
            print(f"         tag {tid} ({tsz:.2f} m): {rng:.2f} m, bearing "
                  f"{brg:+.1f} deg, incidence {inc:.0f} deg, "
                  f"{pxw:.0f} px wide{flag}")
    else:
        print("       WARNING: NO tag is visible from the start square. Startup "
              "alignment would need the rover to move first, which begins the "
              "hands-off phase already misaligned. Move a tag closer.")
    print(f"       suggested rover spawn: x={(START[0] + START[1]) / 2:.2f} y=0.0 yaw=0 (facing +X)")


if __name__ == '__main__':
    main()
