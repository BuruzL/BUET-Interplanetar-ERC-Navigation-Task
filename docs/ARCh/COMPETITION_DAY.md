# Competition Day Runbook — ARCh 2027

Ordered by when you do it. Rule numbers are from the v1.0 rulebook so anything
here can be checked.

The one rule that shapes everything: **after the rover first moves, nobody may
touch any control** (12.5.2). Not a keyboard, not a mouse, not dragging a
window. So everything below happens *before* that moment, and after it you
watch.

---

## A. Before you travel

- [ ] **`git init` and commit everything**, including the ~41 local patches in
      `third_party/`. Right now there is no history — one bad command loses
      the FAST-LIO and FastDEM modifications.
- [ ] Run the full stack once on the **Jetson**, not the laptop, and record the
      real-time factor and per-node processor load. FAST-LIO costs ~37% of a
      laptop core in simulation and the real Mid-360 delivers roughly double
      the returns, so this number has to be re-earned. If it does not fit,
      raise `point_filter_num` **first** — never coarsen `filter_size`, which
      is what caused a 17 cm bias.
- [ ] Print spare AprilTags of the family and size you expect, plus a ruler.
      You will want to sanity-check the detector against a tag you can measure.
- [ ] Verify the rover drives on sand (this is also the SAR requirement, 6.5).
- [ ] Pack: laptop + charger, spare SD card with a known-good image, the
      handheld radios (UHF CB, 476.4250–477.4125 MHz, rule 3.12.1), safety
      glasses for the field team (8.8), tape measure, spare bolts.

---

## B. At on-site registration — the schematic arrives

This is the moment the software gets pointed at the real arena. Rule 12.4.3:
the schematic shows the zones **and the AprilTag locations**.

- [ ] **Photograph the schematic** immediately, and get a second copy.
- [ ] **Physically measure one AprilTag** with a tape measure. You need the
      **outer edge of the black border**, not the paper it is printed on. This
      single number scales every distance the detector reports — telling it
      0.30 m when the tag is 0.75 m makes every range 40% of truth, and the
      result looks plausible rather than broken.
- [ ] Fill in `src/ARCh/arch_missions/config/arena_tags.yaml`:

```yaml
apriltag_node:
  ros__parameters:
    family: 36h11              # confirm against the schematic
    size: <measured>           # black border outer edge
    tag:
      ids:    [ ... ]          # every tag id on the schematic
      frames: ["tag_0", ...]   # keep this naming; the localiser expects it
      sizes:  [ ... ]          # per tag, if they differ

apriltag_localizer:
  ros__parameters:
    world_frame: odom          # odom with SC-PGO off, map with it on
    tag_0: [x, y, z, yaw_deg]  # yaw = direction the tag FACE points, arena frame
    ...
```

- [ ] **Do not edit the generator.** It writes this file for simulation only;
      on the real arena the file is the authority and the generator is ignored.
- [ ] Fill in the zones and goal poses in
      `src/ARCh/arch_missions/config/task12_mission.yaml` (`zone.*`, `pose.*`,
      `start_pose_in_arena`), in the same arena coordinates.
- [ ] Sanity-check the yaw convention on one tag by hand: stand where the rover
      starts, and confirm the tag you can see is the one the layout says faces
      you.

---

## C. Field brief, 10 minutes before setup (8.7)

You must demonstrate, or you risk forfeiting the attempt:

- [ ] E-STOP works and is accessible
- [ ] Signal LEDs functional (3.9)
- [ ] Size and weight within limits (3.4)
- [ ] Cable management (3.17.3)
- [ ] Initial power logger reading recorded (3.17.2.2)
- [ ] Task-specific inspection: **dust-tolerant design** for Excavation &
      Autonomy, paver coverage for Site Preparation (11.6.6)
- [ ] Nominate your base-station and field teams

---

## D. Setup time, at least 10 minutes (8.9)

Bring the stack up in order and **verify each stage before the next**. Do not
skip to sending goals.

```bash
# Everything in one launch: bringup (FAST-LIO2 + ScanContext + GSeg3D + Nav2),
# AprilTag alignment (arena -> map) and the mission, waiting for /mission/start.
#    REAL rover (on the Jetson; sim:=auto picks the real rover there):
ros2 launch arch_missions task12_autonomy.launch.py apriltags:=true auto_start:=false
#    Rehearsal in simulation (laptop; sim:=auto picks Gazebo there):
#    ros2 launch arch_missions task12_autonomy.launch.py apriltags:=true auto_start:=false
```

Verify, in this order:

- [ ] `/livox/lidar` and `/livox/imu` publishing at expected rates
- [ ] **The rover is stationary and level.** FAST-LIO averages the first ~20
      inertial samples to find gravity and assumes both. Starting it on a
      settling or tilted rover permanently tilts the odom frame — observed once
      as 22° of roll on a demonstrably level rover.
- [ ] `odom -> base_footprint` exists and is smooth, not jumping
- [ ] Elevation grid and both costmaps publishing
- [ ] `Managed nodes are active` in the Nav2 log — **if this does not appear,
      fix it now.** After first motion you cannot. If a node hung, kill
      everything, run `./tools/clean_dds_shm.sh`, and relaunch: stale shared
      memory from a previous kill can wedge a node so the whole lifecycle
      never activates.
- [ ] `ros2 topic echo /apriltag_localizer/status` shows a fix, with the
      position roughly matching where you placed the rover. **A confident but
      wrong number here means the layout file is wrong** — check the tag size
      and the yaw convention.
- [ ] `/apriltag/image_annotated` shows green boxes on the tags you expect

---

## E. Last actions before first motion (permitted by 12.5.2.3)

Allowed: initialising the rover, brief calibration such as camera exposure,
arranging the base-station displays. Use it.

- [ ] Set camera exposure for the actual arena lighting. Do not skip this —
      the tag detector depends on contrast, and this is the last chance.
- [ ] Confirm the AprilTag fix has **converged and stopped moving**, and that
      the `rejected` reasons look sane (`oblique` is normal for side-wall
      tags; `unknown_id` or `hamming` means something is wrong with the layout
      or the print).
- [ ] Arrange every window you will want to look at, because you cannot move
      them afterwards.
- [ ] Announce to the team: **hands off from now.**
- [ ] Start the mission (launched earlier with
      `ros2 launch arch_missions task12_autonomy.launch.py apriltags:=true auto_start:=false`):

```bash
ros2 service call /mission/start std_srvs/srv/Trigger
```

---

## F. During the autonomous phase

Watch. Do not touch. Specifically:

- **Do not** reposition a window, nudge a mouse, or press a key (12.5.2.1).
- **Do not** call an intervention unless you are giving up on the autonomous
  points — it ends the phase immediately (12.5.2.4).
- **Each collision costs 10%** (12.5.2.5). Note them as they happen; you will
  want the count afterwards.
- If the rover leaves the arena, **hit the E-STOP at once** (12.5.2.6).
- You *may* touch the controls and stay in the autonomous phase **only** if the
  rover stops within 10 seconds and never moves again (12.5.3.1). That is your
  route to downloading data at the end without forfeiting anything.

---

## G. Site Preparation Task — different rules, use them

**Chapter 11 never requires autonomy.** The word does not appear in it. So all
35 mapping points can be scored **by driving manually**.

- [ ] Drive it by hand, methodically. The map is scored on *coverage,
      completeness, resolution and accuracy* (11.7.7.3).
- [ ] **Get within a few metres of everything.** A 10 cm cube is only about
      7 pixels across at 10 m — too few to detect reliably. Distant sweeps
      will not find the cubes.
- [ ] **Record everything**: LiDAR, camera, poses. Cube coordinates are a
      post-processing product, not a live output.
- [ ] You have **10 minutes after task time** to prepare the presentation
      (11.7.7.4). Extract the cube positions then, and eyeball them before
      submitting.
- [ ] Report coordinates **relative to the rover's starting area** (11.7.3) —
      your own SLAM frame already is that frame, so no conversion is needed.
- [ ] If the E-STOP is hit you may keep processing downloaded data (11.7.6),
      but you cannot then call an intervention or restart the rover.

---

## H. If things go wrong

| Symptom | Do this |
|---|---|
| Nav2 never reports `Managed nodes are active` | Kill all, `./tools/clean_dds_shm.sh`, relaunch. Only possible *before* first motion. |
| Driving is lurchy, stop-go | Processor saturation. Close the Gazebo GUI / RViz displays you do not need. Check `/cmd_vel_nav` is at 20 Hz, not 3. |
| AprilTag fix confident but wrong | Layout file. Check tag size (black border, not paper) and the yaw convention. |
| Odom frame tilted, elevation map sloped | FAST-LIO initialised while moving. Restart it with the rover still. |
| Rover stuck, blocked in front | It should reverse on its own — `BackUp` is first in the recovery order. If it does not, that is the unverified `PathAngleCritic.mode` item. |
| Rover immobilised in soft regolith | Ask the judges to lift/rotate it up to 45° or shift it one wheel width (8.13.3). Indoors *they* must do it (8.4.4). |

---

## I. What this rover cannot do yet

Be honest in planning, so time goes where it pays:

- **No excavation mechanism.** Activities 3 and 4 of Task 12 (30 points) and
  the 45-point berm activity all need a scoop. All 29 joints are drivetrain
  and sensors.
- **No coloured-cube detector.** Site Preparation Activity 4 is worth 35
  points and currently scores 0.
- **Check the arena frame is in use.** `mission_bt` uses the AprilTag
  `arena` frame when it is published (log: `mission: arena frame from TF`);
  without it, zone decisions rest on the rover being placed exactly on the
  nominal start.

Realistically achievable today: **Activities 1 and 2 of Task 12, 20 points.**
Everything else on this list is work between now and March.
