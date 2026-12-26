# ARCh 2027 — Task Breakdown

Source: *Australian Rover Challenge 2027 Rules and Requirements*, **v1.0, 14 Aug 2026**.
Rule numbers are given so you can look anything up. Check the rule before you act on it.

Competition: **18–21 March 2027**, Adelaide.

---


## 0. Words and short forms used in this document

Every short form is written out in full the first time it appears. This table is here
so nobody has to hunt for one.

| Short form | Full name | What it means in plain terms |
|---|---|---|
| ARCh | Australian Rover Challenge | The competition itself |
| CDR | Critical Design Review | A written report showing your design is far enough along to start building |
| SAR | System Acceptance Review | A later report plus a video proving the rover actually works |
| EM | Efficiency Multiplier | A bonus that multiplies your score for building a light, small, low-power rover |
| CRATER | Covered Regolith Analogue Terrain for Experimental Research | The indoor sand arena at Adelaide where the autonomy task is run |
| RAZ | Regolith Acquisition Zone | The area where you dig soil up |
| BCZ | Berm Construction Zone | The area where you dump the soil to build a mound |
| OZ | Obstacle Zone | The strip of obstacles between those two areas |
| Regolith | — | Loose broken rock and dust on the surface of the Moon; here, a sand-like stand-in for it |
| Berm | — | A long low mound of piled-up soil |
| Simulant | — | Fake Moon soil made on Earth to behave like the real thing |
| ISRU | In-Situ Resource Utilisation | Making fuel, water and building material out of what is already on the Moon |
| GNSS | Global Navigation Satellite System | Satellite positioning in general |
| GPS | Global Positioning System | The American satellite positioning system |
| GLONASS / Galileo / Beidou / QZSS | Russian / European / Chinese / Japanese satellite systems | Other satellite positioning systems, all equally banned |
| Magnetometer | — | A digital compass sensor |
| SLAM | Simultaneous Localisation and Mapping | Working out where the rover is *and* drawing a map, at the same time, using only onboard sensors |
| LiDAR | Light Detection and Ranging | A spinning laser that measures distance to everything around it |
| IMU | Inertial Measurement Unit | A sensor that measures acceleration and rotation |
| Odometry | — | Estimating how far you have travelled by watching your own wheels or sensors |
| Drift | — | Slow build-up of position error over time, the main weakness of odometry |
| Loop closure | — | Recognising a place you have been before, and correcting the accumulated drift |
| AprilTag | — | A printed black-and-white square pattern; a camera can work out its exact distance and angle from it |
| Fiducial | — | Any marker deliberately placed to help a robot work out where it is |
| Costmap | — | A grid where each cell holds how dangerous it is to drive there |
| Footprint | — | The outline of the rover as seen from above |
| Teleoperation | — | A human driving the rover by remote control |
| Autonomy | — | The rover deciding and acting on its own, with nobody touching the controls |
| E-STOP | Emergency Stop | The big button that cuts power immediately |
| COTS | Commercial Off-The-Shelf | Parts bought ready-made rather than built by the team |
| SSID | Service Set Identifier | The name of a Wi-Fi network |

---

## 1. How scoring works

| Element | Points |
|---|---|
| 4 competition tasks × (100 in-task + 25 Efficiency Multiplier) | 500 |
| Critical Design Review and System Acceptance Review reports | 100 |
| **Total** | **600** |

- Each task has exactly 100 points of in-task activities (rule 4.2.1).
- The **Efficiency Multiplier** (Appendix D) multiplies your task score. The formula is
  `final score = raw score x EM`, where `EM = 1 + 0.25 x ESF` and ESF (Efficiency
  Scaling Factor) compares your rover's **weight, size and power use** against every
  other team's. In short: a lighter, smaller, lower-power rover scores more. It gives
  nothing for being autonomous. Worth remembering that the onboard computer running our
  software burns power, so heavy software quietly costs points here.
- Penalties are taken as a **percentage of the points you actually earned**, not of the
  maximum. They add together and can take you to zero but not below (rule 4.3). For
  example: score 60 points, then take a 30% and a 20% penalty, and you keep
  60 x (1 - 0.5) = 30 points.

### Dates still ahead of us

| Date | Deliverable |
|---|---|
| 23 Oct 2026 | **Critical Design Review (CDR) due** |
| 05 Feb 2027 | **System Acceptance Review (SAR), plus a "proof of life" video** |
| 05 Mar 2027 | Cost Report |
| 18–21 Mar 2027 | Competition |

The Critical Design Review must describe **"drive control systems (software based)"**
(rule 5.6.7) and any software specific to each task you enter (rule 5.6.8). The System
Acceptance Review needs video proof that you can set up a base station and drive the
rover by remote control on sand (rule 6.5). If either report is rejected on first
submission you get 48 hours to fix it, and it costs **20%** of that report's marks
(rules 5.5, 6.4).

---

## 2. The four tasks, briefly

| Task | Chapter | Software content |
|---|---|---|
| Post-Landing | 9 | Almost none — arm, hose connectors |
| Space Resources | 10 | Almost none — excavation, water extraction, presentation |
| **Site Preparation** | 11 | **Activity 4: Exploratory Mapping — 35 pts** |
| **Excavation & Autonomy** | 12 | **Activities 1–4 autonomous — 50 pts** |

> **The autonomy bucket is 85 points.** The v1.0 changelog says so directly:
> *"The combined points available for autonomy in this task and mapping in the Site
> Preparation Task is now 85."*
> It also warns: *"Teams should expect an increased emphasis on autonomy over the next
> few years… including autonomous operations in each task."*

---

## 3. THE DRIVING-ITSELF TASK — Task 12, Excavation & Autonomy (50 of 100 points)

Run **indoors**, in the CRATER building (Covered Regolith Analogue Terrain for
Experimental Research). The arena is about **4 metres by 10 metres**, filled with
ExM-1P simulant — fake Moon soil, with grains averaging 0.275 mm across, which is
coarser than real Moon dust (rule 8.4.2). The floor is mostly flat. The obstacles are
rocks up to **40 cm** across and holes up to **40 cm** wide or deep (rule 8.4.3).

They hand you a **detailed drawing of the course** when you register in person at the
competition. That drawing also shows **where the AprilTags are on the arena walls and
which ones they are** (rule 12.4.3). AprilTags are printed square patterns that a camera
can use to work out exactly how far away and at what angle it is.

So plan on using those tags to line the rover's own map up with the organisers' drawing.
You will not see the layout until you arrive, so the software has to be easy to point at
a new set of numbers on the day.

### The hands-off phase — rule 12.5.2, the most important rule in the document

This single rule shapes the entire design. Once the rover first moves, nobody on the
team may touch anything:

- The team may touch the controls **only before the rover moves for the first time**.
- **"The controls"** means *anything* a human can operate — keyboard, mouse, touch
  screen, gamepad, joystick. Even **dragging a window on the screen** counts as touching
  the controls (rule 12.5.2.1).
- **"Moving"** is not just driving. The arm moving counts, and so does a camera turning
  or zooming, even if you cannot see it from outside (rule 12.5.2.2).
- Before that first movement you may: start the rover up, do quick adjustments such as
  setting camera brightness, and arrange your screens (rule 12.5.2.3).
- **Asking the judges to step in ends the hands-off phase immediately** and you stop
  earning these points (rule 12.5.2.4).
- **Every time the rover hits an obstacle you lose 10%** of your score for this task
  (rule 12.5.2.5).
- If the rover drives out of the arena, someone must hit the emergency stop button at
  once (rule 12.5.2.6).
- You may touch the controls again *and still count as hands-off* only if the rover
  **comes to a stop within 10 seconds** and never moves again after that
  (rule 12.5.3.1). This is useful for copying data off the rover at the end.
- A team may skip the hands-off phase completely and give up these points (rule 12.5.4).

**What this means for us:** if anything goes wrong, no human is allowed to fix it. If
the navigation software fails to start up, or one program freezes, or the path planner
gives up, the run is simply over. So making the system start reliably every single time
matters just as much as making it navigate well.

### The activities that earn points

| # | Activity | Pts | Rule |
|---|---|---|---|
| 1 | Drive itself out of the start area, with the **whole** rover clear of the starting square | 5 | 12.6 |
| 2 | Drive itself across the Obstacle Zone (OZ) into the Regolith Acquisition Zone (RAZ), finishing fully clear of the Obstacle Zone | 15 | 12.7 |
| 3 | Dig up soil by itself in the Regolith Acquisition Zone | 15 | 12.8 |
| 4 | Drop that soil by itself in the Berm Construction Zone (BCZ) | 15 | 12.9 |
| 5 | Size of the finished mound of soil, built either by itself **or** by remote control | 45 | 12.10 |
| 6 | How well the design copes with dust, and how little dust it throws into the air | 5 | 12.11 |

- **Activity 3** requires the regolith **captured in a rover subsystem, above the
  surface, with the rover ready to drive on** (12.8.3). A scoop that just drags soil along the ground does not count.
- **Activity 5** is scored by volume: 15 pts for ≥ 2000 cm³, then
  `30 × V_yours / V_best` (eq. C.1), measured by **lidar scan** of the marked area.
  This is the biggest single activity in the whole competition, and the rover does **not**
  have to drive itself to earn it — you may do this part by remote control.
- **Activity 6** measures airborne dust with an air-quality meter, differential
  start-to-end (12.11.3). How you drive affects this, so gentle acceleration helps.

> ⚠ **Rules ambiguity to resolve with the organisers.** Rule 12.4.1 says the starting
> zone is *"within a Regolith Acquisition Zone (RAZ)"*, but 12.7.1 says to *"move
> through the designated OZ to the designated RAZ"*. These contradict. Our simulation
> follows the **activity flow** (start → cross OZ → RAZ → return to BCZ), which is the
> only reading where Activity 2 makes sense.

---

## 4. THE MAPPING TASK — Site Preparation, Activity 4 (35 points)

**This is the other half of the autonomy bucket and is easy to overlook** — it lives in
a task whose other activities are mechanical.

Held **outdoors**: arena **no smaller than 15 × 15 m, up to 35 × 35 m**, dry
fine-grained sand (8.3.1). Obstacles (8.3.2):

- Supply caches, footprints **1 × 1 m to 3 × 3 m**
- Rocks from **20 cm** (passable) to **1 m** (must avoid)
- Sand ridges and craters, possibly impassable
- Targets are placed so large terrain features **can** be avoided (8.3.3)
- **30° / 0.5 m embankments and 20 cm drops may be necessary to traverse** (8.3.4)

### What earns points

| Requirement | Pts | Rule |
|---|---|---|
| Report each of **4 cubes** within **300 mm** (2 pts if within 600 mm) | 4 × 5 = 20 | 11.7.4 |
| Quality of map design + justification of format/features | 5 | 11.7.7.3 |
| Quality of the map itself — *coverage, completeness, resolution, accuracy* | 5 | 11.7.7.3 |

- The targets are **four cubes, each 10 cm on every side**, coloured **red, green, blue
  and white**, spread around the arena (rule 11.7.2). They are small, so the rover has to
  get reasonably close to see them.
- You report each cube's position **measured from the rover's own starting area**, not
  from any outside reference. Exactly how that starting frame is defined is explained in
  the briefing on the day (rule 11.7.3).
- You present your results **after** driving is over. You get 10 minutes to prepare and
  may use 5 to 100 slides (rule 11.7.7.4). Anyone from the team may speak, and **the
  presentation still happens even if the rover broke down** (rule 11.7.7.5).
- **You choose what the map looks like and what it shows** (rule 11.7.7.1). You then have
  to explain why those choices make sense for exploring and building on another planet
  (rule 11.7.7.2).
- **Hitting the emergency stop does not end this task.** The team may keep working on
  data already copied off the rover. But you cannot then ask the judges to step in, and
  the rover cannot be switched back on (rule 11.7.6).

> ⚠ **Point discrepancy.** The activity header says **35 points**, but the sub-rules
> itemise only **30** (20 + 5 + 5). Five points are unaccounted for. Worth an email.

### Why this task fits what we have already built

Satellite positioning is banned, so the rover must work out its own position purely from
its own sensors. We already have the parts for that:

- **FAST-LIO** (Fast LiDAR-Inertial Odometry) works out where the rover is, by matching
  each new laser scan against the previous ones and blending that with the motion sensor.
- **SC-PGO** (Scan Context Pose Graph Optimisation) recognises places the rover has
  already visited and corrects the position error that slowly builds up.
- **FastDEM** builds a height map of the ground, so we know what is flat and what is steep.
- **Frontier exploration** picks where to drive next to cover unseen ground.

Two pieces are missing: **finding the coloured cubes with the camera**, and **proving the
position error stays small over a 15 to 35 metre arena** rather than the small indoor one.

---

## 5. Questions people get wrong, answered from the rules

### 5.1 Do they give us a map, or do we have to make one?

**The two tasks are opposites.** Getting this the wrong way round would waste a lot of
work, so it is worth being clear.

| | Task 12 (indoor) | Site Prep A4 (outdoor) |
|---|---|---|
| Map provided? | **Yes** — a schematic | **No** |
| What you do | Digitise theirs | Build one; it *is* the deliverable |
| When you get it | On-site registration | Never |

**Task 12 — they give you a map (12.4.3):**

> *"A detailed schematic map of the course will be provided to teams as they register
> on-site at ARCh. This map will also show the location and nature of AprilTags included
> on arena walls to aid in navigation."*

Three caveats that shape the design:

- It is a **drawing on paper**, not a computer file the rover can read. Somebody has to
  type those measurements into our software.
- You only get it **when you register in person** — not before you fly out. So our
  software has to be **re-aimed at a new layout in a couple of hours**, not rebuilt. This
  is why the Task 12 mission keeps every zone boundary and goal pose as a setting you can
  change from outside the code (`src/ARCh/arch_missions/config/task12_mission.yaml`). On the day you type in numbers
  from the drawing instead of editing and recompiling software under time pressure.
- The drawing also gives the AprilTag positions, and the rule says they are there
  *"to aid in navigation"*. Those tags are how the rover matches its own idea of where it
  is to the organisers' drawing. **So reading AprilTags is not optional for Task 12.**

**Site Prep A4 — you build it (11.7.1, 11.7.7.3):**

> *"Teams must explore and map the broader arena."*
> Scored on *"coverage, completeness, resolution, and accuracy."*

You are given nothing except how to measure positions from the starting area, explained
in the briefing (rule 11.7.3). Where the cubes are is unknown — finding them *is* the task.

### 5.2 Do we have to find the cubes while driving, or can we work it out afterwards?

**Both are allowed, and working it out afterwards is the safer way to get the numbers
you hand in.** The rules clearly expect teams to process data after driving ends:

- **11.7.5** — estimates are submitted *"as part of the presentation at the end of this task"*
- **11.7.7.4** — that presentation begins **10 minutes after task time ends**
- **11.7.6** — if the E-STOP is hit, the base station may remain and *"continue to
  process data they have already downloaded to get coordinates to submit to the judges"*

That last rule exists so that a broken-down rover does not cost you the points. So do
both things:

- **Spot the cubes while driving**, so you know whether you have actually been close
  enough to see each one. Without this you might finish the run having never looked at a cube.
- **Work out the final positions afterwards**, during the 10 minutes before the
  presentation. Nothing has to run fast then, so you can use slower and more accurate
  methods, and a human can check the answer looks sensible before handing it in.

So record the laser scans, the camera images and the rover's position for the whole run,
and treat the final cube positions as something you calculate afterwards, not something
the rover has to announce while driving.

### 5.3 Which tasks actually need the rover to drive itself?

**Only Task 12.** The word "autonomous" does not appear anywhere in chapter 11 at all.
The Site Preparation Task never asks for it, and neither do the Post-Landing or Space
Resources tasks. The no-touching-the-controls rule (12.5.2) applies to Task 12 and
nothing else.

**This means all 35 mapping points can be earned by driving the rover by remote control.**
A human drives, the mapping software builds the map and records everything, and the cube
positions are worked out afterwards. What gets marked is how good the map is and how
accurate the cube positions are — not whether software did the steering.

| | Needs | Autonomy risk |
|---|---|---|
| **35 points** — Site Preparation mapping | Mapping and positioning ✅ · finding the cubes ❌ · a presentable map ~✅ | **none** |
| **50 points** — Task 12 hands-off driving | Must work unattended · AprilTags ❌ · digging mechanism ❌ | total — nobody may fix anything mid-run |

So the mapping points are the cheaper and much safer half of the 85, and the only piece
of software still missing for them is the cube finder.

One more thing follows from this: **the automatic exploration code is not required by
either task.** Task 12 gives you the drawing, so there is nothing to explore, and Task 11
can be driven by hand. It is still worth having, because the map is marked partly on how
much ground it covers and a methodical automatic sweep beats a human driving around, but
it should not come before the items listed in section 8.

---

## 6. Rules that limit what the software is allowed to do

| Constraint | Rule |
|---|---|
| **No satellite positioning of any kind.** GPS (American), GLONASS (Russian), Galileo (European), Beidou (Chinese), QZSS (Japanese), or any positioning system outside the rover, are all banned | 3.13 |
| **No digital compasses (magnetometers)** for working out position or direction. A bought-in part that happens to contain one is allowed, as long as you never read it and can show the judges that you do not | 3.14 |
| **Each time you ask the judges to step in and fix the rover, you lose 10%** of that task's score. Applies to every task | 8.13.2 |
| **Each collision costs 10%**, but only during the hands-off phase of Task 12 | 12.5.2.5 |
| During an intervention, the people on the field must not tell the base station anything about the arena or where the rover is. Doing so **ends the task immediately** | 8.13.6 |
| Your Wi-Fi must use the network name and radio channel you are assigned. Channels 1 and 11 are used during competition runs, channel 6 for practice | 3.12.6-3.12.7 |

So the rover can only work out where it is from: its own wheels, its laser scanner, its
motion sensor, and any markers it can see with a camera. Nothing from outside the rover.

---

## 7. The other two tasks, for completeness

### Post-Landing (chapter 9) — 100 pts
1. Systems Check (20) — descend the lander ramp (**1.6 m wide, 20° decline**),
   circumnavigate the lander, report flight damage
2. Site Evaluation (30) — visit and relay status of three supply caches
3. Processing Plant Maintenance (30) — 6 arm jobs: buttons, switches, dials, plugs
4. Propellant Hose Connection (10) — connect hose to lander, both connector sides
   team-designed; lander gives 4 × M4 holes on a 10 cm square
5. Modular Hose Connection (10) — connect to the processing plant's custom outlet

### Space Resources (chapter 10) — 100 pts
1. Prospecting (8) — image 4 sample sites (2 ice-cemented, 2 ilmenite)
2. Excavation & Processing (50) — extract liquid water; **electrical thermal means
   only**, no reagents or cryogenics, no pre-conditioning (10.5.2.5). Optional
   standalone unit ≤ 40 cm cube, self-powered, own E-STOP. Manual load available at a
   **60% penalty**
3. Presentation (42) — tools used, site imaging, ice/ilmenite wt.% estimates, methods

---

## 8. What we have built, and what is missing

**Built and measured:**
- Nav2 + FAST-LIO + SC-PGO + FastDEM + custom terrain layer, one config for sim and hardware
- Indoor CRATER arena simulation (10 × 4 m) with obstacle slalom
- Outdoor Site Prep arena simulation (25 × 25 m) with lander ramp, dunes, craters,
  30° embankment, caches, rocks, and the four coloured cubes with emitted ground truth
- ARCh mission sequencer: Activities 1 and 2 **PASS**, all navigation legs succeed
- Localisation **0.013 m** mean error over 12 m of indoor driving (300 mm is the
  mapping tolerance — a 23× margin, but only validated indoors)
- twist_mux for multiple command sources, with e-stop lock

**Not built — in priority order, per the reasoning in section 5.3:**

1. **Find the coloured cubes with the camera — 20 points.** Best value for the effort.
   It is the only piece of software still standing between us and the mapping points,
   and those points carry **no risk from the rover driving itself**, because that task
   can be done by remote control.
2. **Read AprilTags and line our map up with the organisers' drawing.** Not optional for
   Task 12. Rule 12.4.3 gives us the tag positions specifically to help us navigate, and
   reading them is how the rover's own idea of position gets matched to the drawing we
   type in on the day.
3. **Check how far the position estimate drifts across a 15 to 35 metre outdoor arena.**
   Our 1.3 cm accuracy figure comes from 12 metres of indoor driving. The mapping task
   allows 30 cm of error, and the outdoor arena is up to 30 times the area, so that
   figure has to be measured again at full size before we rely on it.
4. **A digging and dumping mechanism — 30 points** (Task 12 Activities 3 and 4). This is
   mechanical, not software, but it takes a long time to design and build, so it needs to
   start early.
5. **Detect and count collisions**, so we know how many 10% penalties we are taking.
6. **Put the code under version control.** The workspace is **not tracked by git at all**,
   and we have changed about 41 files inside other people's libraries in `third_party/`
   (21 files in FAST-LIO, 20 in FastDEM; SC-PGO is not even a git repository). If those
   files are lost or overwritten, weeks of work goes with them. This is the biggest
   unmanaged risk in the project.

**Built, but not urgent:**
- Automatic exploration (frontier exploration). Neither task requires it, as explained in
  section 5.3. It still helps the map score, because coverage and completeness are marked,
  but it should not come before the six items above.
