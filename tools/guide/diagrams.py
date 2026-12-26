"""Graphviz sources for the ARCh rover workspace guide. render_all() -> {name: png}."""
import os
import subprocess

FONT = "DejaVu Sans"
C = {  # subsystem colours: (border, fill)
    "sensor": ("#0e7490", "#cffafe"),
    "loc": ("#1d4ed8", "#dbeafe"),
    "map": ("#15803d", "#dcfce7"),
    "nav": ("#c2410c", "#ffedd5"),
    "ctl": ("#6d28d9", "#ede9fe"),
    "hw": ("#b91c1c", "#fee2e2"),
    "gui": ("#334155", "#e2e8f0"),
    "topic": ("#64748b", "#ffffff"),
}

HEAD = f'''
  graph [fontname="{FONT}", fontsize=13, nodesep=0.35, ranksep=0.55, pad=0.25, bgcolor="white"];
  node  [fontname="{FONT}", fontsize=12, shape=box, style="rounded,filled", penwidth=1.6, margin="0.18,0.08"];
  edge  [fontname="{FONT}", fontsize=10.5, color="#475569", penwidth=1.3, arrowsize=0.8];
'''


def n(name, label, kind, extra=""):
    b, f = C[kind]
    return f'  "{name}" [label="{label}", color="{b}", fillcolor="{f}" {extra}];\n'


def cluster(name, label, kind, body):
    b, f = C[kind]
    return (f'  subgraph "cluster_{name}" {{ label="{label}"; fontsize=14; fontcolor="{b}"; '
            f'style="rounded,dashed"; color="{b}"; penwidth=1.4;\n{body}  }}\n')


# 1 ─ system overview ─────────────────────────────────────────────────────────
def system_overview():
    s = "digraph G {\n  rankdir=TB; newrank=true; ranksep=0.75; nodesep=0.45;\n" + HEAD
    s += n("mid360", "Livox Mid-360\\nlidar + IMU (upside down, 20° up)", "sensor")
    s += n("zed", "ZED 2i\\nAprilTags · cubes", "sensor")
    s += n("rc", "SIYI RC\\nvia Pixhawk (MAVLink)", "sensor")
    s += n("gui", "wheel_control_gui  :8081\\nEnable · E-STOP · Explore · ROS 2 tab", "gui")
    s += n("fastlio", "FAST-LIO2\\nlidar-inertial odometry", "loc")
    s += n("ekf", "EKF (ekf:=true)\\nrobot_localization", "loc", ', style="rounded,filled,dashed"')
    s += n("scpgo", "SC-PGO\\nloop closure  map → odom", "loc")
    s += n("cds", "cloud_downsample\\n+ rover self filter", "map")
    s += n("fastdem", "FastDEM\\nelevation map", "map")
    s += n("explore", "frontier_explorer", "nav")
    s += n("nav2", "Nav2\\ncostmaps · Smac · MPPI", "nav")
    s += n("mux", "twist_mux\\npriorities + /e_stop lock", "ctl")
    s += n("swerve", "swerve_drive_controller\\n(ros2_control)", "ctl")
    s += n("hwi", "steadywin_hardware\\nSwerveControl", "hw")
    s += n("motors", "8 × Steadywin GIM\\nsteer 5–8 · drive 3/4/2/1 · can0 1 Mbit/s", "hw")
    s += """
  { rank=same; mid360; zed; rc; }
  { rank=same; fastlio; ekf; gui; }
  { rank=same; scpgo; cds; }
  { rank=same; fastdem; explore; }
  { rank=same; nav2; mux; }
  { rank=same; swerve; hwi; motors; }
  mid360 -> fastlio [label="/livox/lidar · /livox/imu"];
  fastlio -> ekf [style=dashed, label="/Odometry"];
  fastlio -> scpgo [label="/Odometry · scans"];
  fastlio -> cds [label="/cloud_registered_body"];
  cds -> fastdem [label="/fastdem/input_cloud"];
  fastdem -> nav2 [label="terrain gridmap"];
  explore -> nav2 [label="goals"];
  fastlio -> nav2 [label="odom → base_footprint"];
  nav2 -> mux [label="/cmd_vel_nav"];
  rc -> gui [label="RC"];
  gui -> mux [label="/cmd_vel_web"];
  mux -> swerve [label="cmd_vel"];
  swerve -> hwi [label="8 interfaces"];
  hwi -> motors [label="CAN", dir=both];
  gui -> hwi [style=dashed, label="estop · home · params"];
  zed -> explore [style=dotted];
}
"""
    return s


# 2 ─ node / topic graph ──────────────────────────────────────────────────────
def node_graph():
    s = "digraph G {\n  rankdir=TB; newrank=true; ranksep=0.8; nodesep=0.35;\n" + HEAD
    s += n("livox", "livox_lidar_publisher", "sensor")
    s += n("fastlio", "laser_mapping\\n(FAST-LIO)", "loc")
    s += n("relay", "odom_relay\\n(ekf:=false)", "loc")
    s += n("ekf", "ekf_filter_node_odom\\n(ekf:=true)", "loc", ', style="rounded,filled,dashed"')
    s += n("pgo", "laserPGO\\n(SC-PGO)", "loc")
    s += n("octo", "octomap_server", "map")
    s += n("cds", "cloud_downsample", "map")
    s += n("dem", "fastdem", "map")
    s += n("lcm", "local_costmap", "nav")
    s += n("gcm", "global_costmap", "nav")
    s += n("fe", "frontier_explorer", "nav")
    s += n("bt", "bt_navigator", "nav")
    s += n("plan", "planner_server", "nav")
    s += n("ctrl", "controller_server\\n(MPPI)", "nav")
    s += n("vs", "velocity_smoother", "nav")
    s += n("pub", "ros2 topic pub\\n/cmd_vel", "gui", ', style="rounded,filled,dashed"')
    s += n("gui", "wheel_control_gui", "gui")
    s += n("mux", "twist_mux", "ctl")
    s += n("cm", "controller_manager\\n+ controllers", "ctl")
    s += n("hw", "/swervecontrol\\nsteadywin_hardware", "hw")
    s += n("rsp", "robot_state_publisher", "gui")
    s += """
  { rank=same; livox; fastlio; }
  { rank=same; relay; ekf; pgo; octo; }
  { rank=same; cds; dem; }
  { rank=same; lcm; gcm; fe; }
  { rank=same; bt; plan; ctrl; }
  { rank=same; vs; pub; gui; }
  { rank=same; mux; cm; hw; rsp; }
  livox -> fastlio [label="/livox/lidar 10 Hz\\n/livox/imu 200 Hz"];
  fastlio -> relay [label="/Odometry"];
  fastlio -> ekf [style=dashed];
  fastlio -> pgo [label="/Odometry + body cloud"];
  pgo -> octo [label="/aft_pgo_map"];
  fastlio -> cds [label="/cloud_registered_body"];
  cds -> dem [label="/fastdem/input_cloud"];
  dem -> lcm [label="gridmap"]; dem -> gcm;
  gcm -> fe [label="costmap"];
  fe -> bt [label="navigate_to_pose"];
  relay -> bt [label="/odometry/local"];
  gcm -> plan; lcm -> ctrl;
  bt -> plan; bt -> ctrl;
  ctrl -> vs [label="/cmd_vel_ctrl"];
  vs -> mux [label="/cmd_vel_nav (10)"];
  pub -> mux [label="/cmd_vel (50)"];
  gui -> mux [label="/cmd_vel_web (110) · /e_stop"];
  mux -> cm [label="/swerve_drive_controller/cmd_vel"];
  cm -> hw [label="interfaces", dir=both];
  gui -> hw [style=dashed, label="services · telemetry", dir=both];
  gui -> cm [style=dashed, label="set_mode · switch"];
  cm -> rsp [label="/joint_states"];
}
"""
    return s


# 3 ─ TF tree ─────────────────────────────────────────────────────────────────
def tf_tree():
    s = "digraph G {\n  rankdir=TB; ranksep=0.45;\n" + HEAD
    s += n("map", "map", "loc")
    s += n("odom", "odom\\n(gravity-aligned, origin = start pose)", "loc")
    s += n("bf", "base_footprint\\n(ground under the rover)", "gui")
    s += n("bl", "base_link", "gui")
    s += n("lidar", "livox_frame\\nxyz (0, 0, 0.83) from base_footprint\\nrpy (π, +20°, π)", "sensor")
    s += n("imu", "imu_link\\nMid-360 internal IMU", "sensor")
    s += n("zed", "zed2i_camera_link\\nxyz (0.095, 0, 0.673) from base_footprint", "sensor")
    s += n("susp", "left / right_suspension_joint\\n(passive rockers, held at 0)", "gui")
    s += n("mount", "FL / FR / BL / BR _mount_link\\nsteering joints (axis −z)", "ctl")
    s += n("wheel", "FL / FR / BL / BR _wheel_link\\ndrive joints (left −y, right +y)", "ctl")
    s += '''
  map -> odom [label="SC-PGO (laserPGO)\\njumps when a loop closes\\nidentity if scan_context:=false", color="#1d4ed8"];
  odom -> bf [label="FAST-LIO (tf_en) when ekf:=false / slam.launch\\nEKF when ekf:=true — exactly ONE publisher", color="#1d4ed8"];
  bf -> bl [label="URDF (robot_state_publisher)"];
  bl -> lidar; bl -> imu; bl -> zed;
  bl -> susp [label="suspension_state_publisher"];
  susp -> mount [label="/joint_states (steer)"];
  mount -> wheel [label="/joint_states (drive)"];
}
'''
    return s


# 4 ─ ros2_control structure ──────────────────────────────────────────────────
def ros2_control():
    s = "digraph G {\n  rankdir=TB; ranksep=0.8; compound=true;\n" + HEAD
    ctrls = (n("jsb", "joint_state_broadcaster\\nACTIVE → /joint_states", "ctl") +
             n("sdc", "swerve_drive_controller\\nACTIVE (default)\\nin: ~/cmd_vel, ~/set_mode\\nout: ~/odom, ~/current_mode", "ctl") +
             n("msc", "manual_steer_controller\\ninactive · 4 × position\\nin: ~/commands", "ctl") +
             n("wvc", "wheel_velocity_controller\\ninactive · 4 × velocity\\nin: ~/commands", "ctl"))
    s += cluster("cm", "controller_manager  (100 Hz)", "ctl", ctrls)
    ifs = (n("cif", "COMMAND interfaces\\nFL/FR/BL/BR_mount_joint/position\\nFL/FR/BL/BR_wheel_joint/velocity", "hw") +
           n("sif", "STATE interfaces\\n*_mount_joint/position\\n*_wheel_joint/velocity + position", "hw") +
           n("srv", "services on /swervecontrol\\nestop (SetBool) · capture_zero (0xB1)\\nzero_here · go_home (0xC4)\\nclear_faults (0xAF) · push_params\\ntopic ~/telemetry (10 Hz)", "hw"))
    s += cluster("hw", "hardware component SwerveControl — steadywin_hardware/SteadywinSystem", "hw", ifs)
    s += n("can", "SocketCAN can0\\n1 Mbit/s", "hw")
    mot = (n("st", "steer  FL 5 · FR 6 · BL 7 · BR 8\\nGIM6010-36 · position 0xC2", "hw") +
           n("dr", "drive  FL 3 · FR 4 · BL 2 · BR 1\\nGIM8108-9 · speed 0xC1", "hw"))
    s += cluster("mot", "Steadywin GIM drivers", "hw", mot)
    s += '''
  sdc -> cif [label="claims all 8"];
  msc -> cif [label="claims 4 steer", style=dashed];
  wvc -> cif [label="claims 4 drive", style=dashed];
  sif -> jsb; sif -> sdc [label="measured angles / speeds"];
  cif -> can [label="write() every cycle"];
  can -> sif [label="read(): replies, 0xAE status poll", dir=back];
  srv -> can [style=dashed];
  can -> st; can -> dr;
}
'''
    return s


# 5 ─ command arbitration + safety ────────────────────────────────────────────
def command_flow():
    s = "digraph G {\n  rankdir=TB; newrank=true; ranksep=0.7; nodesep=0.3;\n" + HEAD
    s += n("web", "/cmd_vel_web  110\\nwheel_control_gui", "gui")
    s += n("joy", "/cmd_vel_joy  100\\njoystick", "gui")
    s += n("key", "/cmd_vel_key  90\\nkeyboard teleop", "gui")
    s += n("cv", "/cmd_vel  50\\nscripts / tests", "gui")
    s += n("nav", "/cmd_vel_nav  10\\nNav2", "nav")
    s += n("lock", "/e_stop  lock 255\\n= GUI E-STOP", "hw")
    s += n("mux", "twist_mux\\nhighest live input wins · dead after 0.5 s", "ctl")
    s += n("sdc", "swerve_drive_controller\\nswerve · ackermann · spot · crab\\nslew · steer-ready gate · 0.5 s timeout", "ctl")
    s += n("joint", "joint path (drive owner = GUI)\\nmanual_steer + wheel_velocity\\ndiff · manual · test bench", "ctl", ', style="rounded,filled,dashed"')
    s += n("guis", "GUI disabled or E-STOP", "gui")
    s += n("hw", "steadywin_hardware", "hw")
    s += n("latch", "RELEASE LATCH\\n~/estop = true → 0xCF to every\\nmotor every cycle", "hw")
    s += """
  { rank=same; web; joy; key; }
  { rank=same; cv; nav; lock; }
  web -> cv [style=invis]; joy -> nav [style=invis]; key -> lock [style=invis];
  { rank=same; sdc; joint; guis; }
  { rank=same; hw; latch; }
  web -> mux; joy -> mux; key -> mux; cv -> mux; nav -> mux; lock -> mux [color="#b91c1c"];
  mux -> sdc [label="/swerve_drive_controller/cmd_vel"];
  sdc -> hw; joint -> hw [style=dashed];
  guis -> latch [color="#b91c1c", label="latched while disabled"];
  latch -> hw [color="#b91c1c", label="overrides every command"];
}
"""
    return s


# 6 ─ wheel_control_gui internals ─────────────────────────────────────────────
def gui_internals():
    s = "digraph G {\n  rankdir=TB; ranksep=0.6;\n" + HEAD
    s += n("browser", "Browser\\nindex.html · app.js · ros.js\\nDrive · Test bench · Setup · ROS 2", "gui")
    s += n("api", "api.py\\nFastAPI + WebSocket\\n(state 20 Hz, commands)", "gui")
    s += n("ctl", "Controller (50 Hz loop)\\nkinematics · slew · mirroring\\nalignment gate · safety chain\\nhoming · test bench · RC · bindings", "gui")
    s += n("real", "RealBus\\ncan0 (--backend can)\\n= wheel-control.service", "hw")
    s += n("sim", "SimBus\\n(--sim)", "gui", ', style="rounded,filled,dashed"')
    s += n("rosbus", "RosBus (ros2_bus.py)\\nframes → joint cmds / services / params\\nreplies ← joint_states + telemetry", "ctl")
    s += n("bridge", "RosBridge (ros2_bridge.py)\\nrclpy node 'wheel_control_gui'\\ndrive owner · Twist · E-STOP lock\\ncontroller switch · exploration", "ctl")
    s += n("ros", "ROS 2 graph\\ncontroller_manager · /swervecontrol\\ntwist_mux · Nav2", "ctl")
    s += n("proc", "child processes\\ndrivetrain.launch.py (unless --attach)\\nexploration.launch.py (Explore)", "nav")
    s += '''
  browser -> api [dir=both, label="HTTP / WS"];
  api -> ctl [dir=both];
  ctl -> real [label="one of", style=dashed];
  ctl -> sim [style=dashed];
  ctl -> rosbus [label="--backend ros2_control"];
  rosbus -> bridge [dir=both];
  ctl -> bridge [label="on_control_tick()"];
  bridge -> ros [dir=both];
  bridge -> proc;
}
'''
    return s


# 7 ─ FAST-LIO pipeline ───────────────────────────────────────────────────────
def fastlio():
    s = "digraph G {\n  rankdir=TB; ranksep=0.5;\n" + HEAD
    s += n("in", "/livox/lidar\\nCustomMsg, per-point time\\n(xfer_format 1)", "sensor")
    s += n("imu", "/livox/imu\\n200 Hz, queue 2000", "sensor")
    s += n("pre", "preprocess\\nblind 0.5 m · point_filter_num 1\\nscan_line 4 · lidar_type 1", "loc")
    s += n("prop", "IMU propagation\\nacc_cov · gyr_cov\\nb_acc_cov · b_gyr_cov", "loc")
    s += n("desk", "deskew\\n(undistort each point\\nto scan end)", "loc")
    s += n("ds", "voxel downsample\\nfilter_size_surf 0.15", "loc")
    s += n("iekf", "iterated EKF\\npoint-to-plane vs map\\nmax_iteration 6", "loc")
    s += n("map", "ikd-tree map\\nfilter_size_map 0.15\\ncube_side 100 m · det_range 40 m", "loc")
    s += n("out", "outputs (async threads)\\n/Odometry (odom → base_footprint,\\n  cov floors 4e-4 m², 1e-5 rad²)\\nTF if tf_en · /cloud_registered(_body)\\n/Laser_map 1 Hz · /path", "loc")
    s += '''
  in -> pre -> desk; imu -> prop -> desk;
  desk -> ds -> iekf; map -> iekf [label="nearest planes"]; iekf -> map [label="add points"];
  iekf -> out;
  prop -> iekf [label="prior"];
}
'''
    return s


# 8 ─ Nav2 pipeline ───────────────────────────────────────────────────────────
def nav2():
    s = "digraph G {\n  rankdir=TB; ranksep=0.55;\n" + HEAD
    s += n("dem", "FastDEM gridmap\\nslope · step · roughness", "map")
    s += n("tl", "rover_terrain_layer\\nslope > 20° · step > 0.15 m\\nroughness > 0.05 m → lethal", "nav")
    s += n("inf", "inflation_layer\\nradius 0.70 m\\nscaling 9 (local) / 3 (global)", "nav")
    s += n("lcm", "local costmap\\n6 × 6 m rolling · 0.1 m\\nodom frame", "nav")
    s += n("gcm", "global costmap\\n40 × 40 m fixed · 0.1 m\\nodom · tracks unknown", "nav")
    s += n("bt", "bt_navigator\\nnavigate_to_pose_terrain.xml", "nav")
    s += n("pl", "planner_server\\nSmacPlanner2D", "nav")
    s += n("mppi", "controller_server 20 Hz\\nMPPI Omni\\nvx ≤ 0.45 · vy ≤ 0.12 · wz ≤ 0.9", "nav")
    s += n("vs", "velocity_smoother 50 Hz\\nopen loop", "nav")
    s += n("beh", "behavior_server\\nspin · backup · crab_walk …", "nav")
    s += n("mux", "twist_mux", "ctl")
    s += '''
  dem -> tl; tl -> lcm; tl -> gcm; inf -> lcm; inf -> gcm;
  gcm -> pl; lcm -> mppi;
  bt -> pl [label="path"]; bt -> mppi [label="follow"]; bt -> beh [label="recovery"];
  mppi -> vs [label="/cmd_vel_ctrl"]; beh -> vs;
  vs -> mux [label="/cmd_vel_nav"];
}
'''
    return s


# 9 ─ launch composition ──────────────────────────────────────────────────────
def launches():
    s = "digraph G {\n  rankdir=LR; ranksep=0.5; nodesep=0.2;\n" + HEAD
    s += n("rb", "real_bringup.launch.py\\n(everything)", "gui", ', fontsize=13')
    steps = [
        ("t0", "t = 0 s  drivetrain.launch.py\\nCAN up · robot_state_publisher · controller_manager\\nspawners: jsb → swerve → manual_steer → wheel_velocity\\ntwist_mux · suspension_state_publisher", "ctl"),
        ("t4", "t = 4 s  wheel_control_gui\\n--backend ros2_control --attach --port 8081", "gui"),
        ("t8", "t = 8 s  localisation\\nEKF  or  odom_relay (ekf:=false)\\nlocalization.launch.py: FAST-LIO + cloud_downsample", "loc"),
        ("t14", "t = 14 s  loop_closure.launch.py\\nSC-PGO + octomap_server", "loc"),
        ("t18", "t = 18 s  mapping.launch.py\\nFastDEM (local mode)", "map"),
        ("t24", "t = 24 s  navigation.launch.py\\nNav2", "nav"),
    ]
    for k, lbl, kind in steps:
        s += n(k, lbl, kind)
    s += "  rb -> t0; rb -> t4; rb -> t8; rb -> t14; rb -> t18; rb -> t24;\n"
    s += n("lv", "msg_MID360_launch.py\\n(Livox driver — separate)", "sensor")
    s += n("slam", "slam.launch.py\\n(mapping only)", "gui")
    s += n("lio", "lio_mapping.launch.py\\nLivox driver · rsp · FAST-LIO (tf on)\\ndummy joint states", "loc")
    s += n("lc2", "loop_closure.launch.py\\n(scan_context:=true)", "loc")
    s += n("ex", "exploration.launch.py\\n(GUI Explore button)", "nav")
    s += "  slam -> lio; slam -> lc2;\n"
    s += '  { rank=same; lv; slam; ex; }\n}\n'
    return s


def render_all(outdir):
    os.makedirs(outdir, exist_ok=True)
    graphs = {"system": system_overview(), "nodes": node_graph(), "tf": tf_tree(),
              "ros2_control": ros2_control(), "command": command_flow(), "gui": gui_internals(),
              "fastlio": fastlio(), "nav2": nav2(), "launch": launches()}
    out = {}
    for name, src in graphs.items():
        dot = os.path.join(outdir, name + ".dot")
        png = os.path.join(outdir, name + ".png")
        with open(dot, "w") as f:
            f.write(src)
        subprocess.run(["dot", "-Tpng", "-Gdpi=170", dot, "-o", png], check=True)
        out[name] = png
    return out
