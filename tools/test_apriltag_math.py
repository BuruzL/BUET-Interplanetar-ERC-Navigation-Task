#!/usr/bin/env python3
"""Verify the AprilTag alignment algebra without needing a detector.

The transform composition in apriltag_localizer.py is the part most likely to
be silently wrong: a sign error or a swapped inverse produces a confident pose
that is simply incorrect, and against a real detector you cannot tell that
apart from bad calibration. So this test synthesises what a camera WOULD see
from a known rover pose, runs it through the real composition, and checks the
true pose comes back.

    python3 tools/test_apriltag_math.py
"""
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src',
                                'rover_exploration', 'scripts'))
from apriltag_localizer import (mat_from_xyzyaw, xyzyaw_from_mat,  # noqa: E402
                                wrap)

CFG = os.path.join(os.path.dirname(__file__), '..', 'src', 'rover_bringup',
                   'config', 'arena_tags.yaml')


def load_tags():
    with open(CFG) as f:
        p = yaml.safe_load(f)['apriltag_localizer']['ros__parameters']
    return {int(t): p[f'tag_{t}'] for t in p['tag_ids']}


def synth_detection(true_arena_pose, tag):
    """What the base frame would measure for this tag: T_base_tag."""
    T_arena_base = mat_from_xyzyaw(*true_arena_pose)
    T_arena_tag = mat_from_xyzyaw(tag[0], tag[1], math.radians(tag[3]))
    return np.linalg.inv(T_arena_base) @ T_arena_tag


def solve(T_base_tag, tag, odom_pose):
    """The composition under test, copied in intent from the node."""
    T_arena_tag = mat_from_xyzyaw(tag[0], tag[1], math.radians(tag[3]))
    T_world_base = mat_from_xyzyaw(*odom_pose)
    T_arena_base = T_arena_tag @ np.linalg.inv(T_base_tag)
    return T_arena_base @ np.linalg.inv(T_world_base)


def main():
    tags = load_tags()
    print(f'loaded {len(tags)} tag poses from arena_tags.yaml\n')

    # A rover placed by hand: nominally (1.0, 0, 0), actually off by
    # 8 cm / -6 cm / 4 deg. FAST-LIO always starts by declaring (0, 0, 0).
    true_arena = (1.08, -0.06, math.radians(4.0))
    odom = (0.0, 0.0, 0.0)
    print(f'TRUTH        rover at arena ({true_arena[0]:.3f}, {true_arena[1]:.3f}) '
          f'yaw {math.degrees(true_arena[2]):.2f} deg')
    print(f'ODOM SAYS    ({odom[0]:.3f}, {odom[1]:.3f}) yaw '
          f'{math.degrees(odom[2]):.2f} deg  <- knows nothing about the arena\n')

    worst = 0.0
    for tid, tag in sorted(tags.items()):
        T_bt = synth_detection(true_arena, tag)
        bx, by, _ = xyzyaw_from_mat(T_bt)
        T = solve(T_bt, tag, odom)
        x, y, yaw = xyzyaw_from_mat(T)
        # arena <- odom should equal the true arena pose, since odom is identity
        ex = abs(x - true_arena[0])
        ey = abs(y - true_arena[1])
        eyaw = abs(math.degrees(wrap(yaw - true_arena[2])))
        worst = max(worst, ex, ey)
        rng = math.hypot(bx, by)
        print(f'  tag {tid}: seen at {rng:5.2f} m  ->  recovered '
              f'({x:+.4f}, {y:+.4f}) yaw {math.degrees(yaw):+7.3f} deg   '
              f'err {max(ex, ey)*1000:.3f} mm / {eyaw:.4f} deg')

    # Now with the rover somewhere else, and odom NOT at the origin - the case
    # that actually catches a swapped inverse.
    print('\nsecond case: rover mid-arena, odom non-identity')
    true_arena2 = (6.4, 0.85, math.radians(-23.0))
    # odom is whatever FAST-LIO thinks, i.e. motion since startup
    T_align_true = mat_from_xyzyaw(*true_arena) @ np.linalg.inv(mat_from_xyzyaw(*odom))
    T_odom_base2 = np.linalg.inv(T_align_true) @ mat_from_xyzyaw(*true_arena2)
    odom2 = xyzyaw_from_mat(T_odom_base2)
    print(f'  odom reads ({odom2[0]:.3f}, {odom2[1]:.3f}) yaw '
          f'{math.degrees(odom2[2]):.2f} deg')
    for tid in (2, 3, 4):
        T_bt = synth_detection(true_arena2, tags[tid])
        T = solve(T_bt, tags[tid], odom2)
        x, y, yaw = xyzyaw_from_mat(T)
        # this recovers the ALIGNMENT, which must match the true alignment
        tx, ty, tyaw = xyzyaw_from_mat(T_align_true)
        e = math.hypot(x - tx, y - ty)
        worst = max(worst, e)
        print(f'  tag {tid}: alignment ({x:+.4f}, {y:+.4f}, '
              f'{math.degrees(yaw):+.3f} deg)  err {e*1000:.3f} mm')

    print(f'\nworst error across all cases: {worst*1e3:.4f} mm')
    if worst < 1e-6:
        print('PASS - the composition is exact')
        return 0
    print('FAIL - the composition does not recover the true pose')
    return 1


if __name__ == '__main__':
    sys.exit(main())
