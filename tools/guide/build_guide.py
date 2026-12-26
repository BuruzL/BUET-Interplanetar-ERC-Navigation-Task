"""Build the ARCh rover workspace guide PDF (A4 landscape).

Text / table pages: reportlab. Diagrams: graphviz rendered as vector PDF and
stamped onto reserved diagram pages with pypdf, so they stay sharp at any zoom.
"""
import os
import subprocess
import sys

from pypdf import PdfReader, PdfWriter, Transformation
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (BaseDocTemplate, Frame, KeepTogether, NextPageTemplate,
                                PageBreak, PageTemplate, Paragraph, Spacer, Table,
                                TableStyle)

import diagrams

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "guide.pdf")

FD = "/usr/share/fonts/truetype/dejavu/"
pdfmetrics.registerFont(TTFont("DV", FD + "DejaVuSans.ttf"))
pdfmetrics.registerFont(TTFont("DVB", FD + "DejaVuSans-Bold.ttf"))
pdfmetrics.registerFont(TTFont("DVM", FD + "DejaVuSansMono.ttf"))
from reportlab.pdfbase.pdfmetrics import registerFontFamily  # noqa: E402
registerFontFamily("DV", normal="DV", bold="DVB", italic="DV", boldItalic="DVB")

PAGE = landscape(A4)
W, H = PAGE
M = 14 * mm
NAVY = colors.HexColor("#0f172a")
ACCENT = colors.HexColor("#1d4ed8")
GREY = colors.HexColor("#64748b")
LIGHT = colors.HexColor("#f1f5f9")
LINE = colors.HexColor("#cbd5e1")
SECTION_COL = {"sensor": "#0e7490", "loc": "#1d4ed8", "map": "#15803d", "nav": "#c2410c",
               "ctl": "#6d28d9", "hw": "#b91c1c", "gui": "#334155"}

sty = {
    "title": ParagraphStyle("title", fontName="DVB", fontSize=30, leading=36, textColor=NAVY),
    "subtitle": ParagraphStyle("subtitle", fontName="DV", fontSize=14, leading=19, textColor=GREY),
    "h1": ParagraphStyle("h1", fontName="DVB", fontSize=17, leading=21, textColor=NAVY,
                         spaceBefore=2, spaceAfter=6),
    "h2": ParagraphStyle("h2", fontName="DVB", fontSize=12, leading=15, textColor=ACCENT,
                         spaceBefore=8, spaceAfter=3),
    "body": ParagraphStyle("body", fontName="DV", fontSize=9.4, leading=12.8, alignment=TA_LEFT,
                           spaceAfter=4),
    "bullet": ParagraphStyle("bullet", fontName="DV", fontSize=9.4, leading=12.6, leftIndent=11,
                             bulletIndent=2, spaceAfter=1.5),
    "cell": ParagraphStyle("cell", fontName="DV", fontSize=8.2, leading=10.2),
    "cellb": ParagraphStyle("cellb", fontName="DVB", fontSize=8.2, leading=10.2),
    "head": ParagraphStyle("head", fontName="DVB", fontSize=8.4, leading=10.4, textColor=colors.white),
    "code": ParagraphStyle("code", fontName="DVM", fontSize=8.4, leading=11, textColor=NAVY,
                           backColor=LIGHT, borderPadding=(4, 5, 4, 5), spaceBefore=3, spaceAfter=6),
    "caption": ParagraphStyle("caption", fontName="DV", fontSize=9, leading=12, textColor=GREY),
    "callout": ParagraphStyle("callout", fontName="DV", fontSize=9.2, leading=12.5, textColor=NAVY,
                              backColor=colors.HexColor("#fef9c3"), borderColor=colors.HexColor("#eab308"),
                              borderWidth=0.8, borderPadding=(5, 6, 5, 6), spaceBefore=5, spaceAfter=7),
}


def P(t, s="body"):
    return Paragraph(t, sty[s])


def B(items):
    return [Paragraph(i, sty["bullet"], bulletText="•") for i in items]


def code(t):
    t = t.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    return Paragraph(t.replace("\n", "<br/>").replace("  ", "&nbsp;&nbsp;"), sty["code"])


def table(header, rows, widths, colour=ACCENT, bold_first=True):
    data = [[Paragraph(h, sty["head"]) for h in header]]
    for r in rows:
        data.append([Paragraph(str(c), sty["cellb" if (i == 0 and bold_first) else "cell"])
                     for i, c in enumerate(r)])
    t = Table(data, colWidths=[w * mm for w in widths], repeatRows=1)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colour),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, LIGHT]),
        ("GRID", (0, 0), (-1, -1), 0.4, LINE),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("TOPPADDING", (0, 0), (-1, -1), 3), ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
        ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4),
    ]))
    return t


# ── page decorations ─────────────────────────────────────────────────────────
state = {"section": "", "kind": "gui"}
DIAGRAM_PAGES = []  # (page_number, diagram_name) filled while building


class SectionMark(Spacer):
    """Zero-size flowable that switches the running header."""
    def __init__(self, title, kind):
        super().__init__(0, 0)
        self.title, self.kind = title, kind

    def draw(self):
        state["section"], state["kind"] = self.title, self.kind


class DiagramSlot(Spacer):
    """Reserves the rest of a diagram page; remembers where the vector goes."""
    def __init__(self, name, title, caption, kind):
        super().__init__(W - 2 * M, 10)
        self.name, self.title, self.caption, self.kind = name, title, caption, kind

    def wrap(self, aw, ah):
        self._ah = ah - 1
        return aw, ah - 1

    def draw(self):
        c = self.canv
        page = c.getPageNumber()
        DIAGRAM_PAGES.append((page, self.name))
        col = colors.HexColor(SECTION_COL[self.kind])
        c.setFillColor(col)
        c.rect(0, self.height_used - 22, 5, 20, fill=1, stroke=0)
        c.setFillColor(NAVY)
        c.setFont("DVB", 15)
        c.drawString(10, self.height_used - 17, self.title)
        c.setFont("DV", 9)
        c.setFillColor(GREY)
        c.drawString(10, self.height_used - 31, self.caption)
        c.setStrokeColor(LINE)
        c.setLineWidth(0.6)
        c.roundRect(0, 0, W - 2 * M, self.height_used - 40, 6, stroke=1, fill=0)

    def drawOn(self, canvas, x, y, _sW=0):
        self.height_used = self._ah
        return super().drawOn(canvas, x, y, _sW)

    def wrapOn(self, canv, aw, ah):
        self._ah = ah - 1
        return aw, ah - 1


def on_page(c, doc):
    c.saveState()
    col = colors.HexColor(SECTION_COL.get(state["kind"], "#334155"))
    c.setFillColor(col)
    c.rect(0, H - 7 * mm, W, 7 * mm, fill=1, stroke=0)
    c.setFillColor(colors.white)
    c.setFont("DVB", 9)
    c.drawString(M, H - 4.7 * mm, "ARCh ROVER · JETSON WORKSPACE GUIDE")
    c.setFont("DV", 9)
    c.drawRightString(W - M, H - 4.7 * mm, state["section"])
    c.setFillColor(GREY)
    c.setFont("DV", 8)
    c.drawString(M, 6 * mm, "~/ARCh_rover_real_ws · github.com/InterplanetarCodebase/ARCh_rover_real_ws")
    c.drawRightString(W - M, 6 * mm, f"page {doc.page}")
    c.restoreState()


def on_cover(c, doc):
    c.saveState()
    c.setFillColor(NAVY)
    c.rect(0, 0, 95 * mm, H, fill=1, stroke=0)
    y = H - 40 * mm
    for kind, label in (("sensor", "SENSORS"), ("loc", "LOCALISATION"), ("map", "MAPPING"),
                        ("nav", "NAVIGATION"), ("ctl", "CONTROL"), ("hw", "HARDWARE"),
                        ("gui", "OPERATOR GUI")):
        c.setFillColor(colors.HexColor(SECTION_COL[kind]))
        c.roundRect(16 * mm, y, 62 * mm, 11 * mm, 3 * mm, fill=1, stroke=0)
        c.setFillColor(colors.white)
        c.setFont("DVB", 11)
        c.drawString(21 * mm, y + 3.8 * mm, label)
        y -= 16 * mm
    c.restoreState()


# ── content ──────────────────────────────────────────────────────────────────
def section(title, kind):
    return [NextPageTemplate("normal"), PageBreak(), SectionMark(title, kind)]


def diagram(name, title, caption, kind):
    return [NextPageTemplate("normal"), PageBreak(), SectionMark(title, kind),
            DiagramSlot(name, title, caption, kind)]


def build_story():
    s = []
    # ── cover ──
    s += [Spacer(1, 38 * mm), P("ARCh Rover", "title"),
          P("Jetson deployment workspace — architecture, control logic,<br/>"
            "ros2_control interfacing and tuning guide", "subtitle"), Spacer(1, 10 * mm)]
    s += [table(["", ""], [
        ["Workspace", "~/ARCh_rover_real_ws  (ROS 2 Jazzy, colcon, symlink-install)"],
        ["Platform", "Jetson Orin NX · JetPack 7.2.1 (L4T 39.2) · Ubuntu 24.04 · CUDA 13.2"],
        ["Middleware", "CycloneDDS (rmw_cyclonedds_cpp), ROS_DOMAIN_ID 0, ~/Scripts/cyclonedds.xml"],
        ["Companion workspaces", "~/ws_livox (livox_ros_driver2), ~/ws_zed (zed-ros2-wrapper)"],
        ["Repository", "github.com/InterplanetarCodebase/ARCh_rover_real_ws"],
        ["State described", "2026-09-30 · PR #2 (ros2_control GUI, exploration, FAST-LIO-only, self filter)"],
    ], [42, 120], colour=NAVY)]
    s += [Spacer(1, 8 * mm),
          P("How to read this: every section opens with a diagram (vector graphics — zoom in "
            "freely), followed by what each block does and a <b>parameter table</b> with the value "
            "in the workspace, what it controls, and <b>when to change it</b>. Colours are "
            "consistent throughout: cyan sensors, blue localisation, green mapping, orange "
            "navigation, purple control, red hardware, slate operator GUI.", "caption")]

    # ── 1 overview ──
    s += diagram("system", "1 · The whole system at a glance",
                 "Sensors → localisation → mapping → navigation → command arbitration → ros2_control → motors, "
                 "with the operator GUI supervising.", "gui")
    s += section("1 · Overview", "gui")
    s += [P("1 · What is happening here", "h1"),
          P("The rover is a four-module swerve drive (independent steering + drive per wheel) "
            "driven by eight Steadywin GIM actuators on one CAN bus. A Livox Mid-360 lidar with a "
            "built-in IMU, mounted upside down on a front shaft, provides everything the autonomy "
            "needs: FAST-LIO2 turns lidar + IMU into a drift-free pose, SC-PGO closes loops, "
            "FastDEM builds a terrain elevation map, and Nav2 plans and drives on a terrain-aware "
            "costmap. Every velocity command — Nav2, the GUI, a joystick, a script — is arbitrated "
            "by twist_mux and executed by ros2_control's swerve_drive_controller through the "
            "steadywin_hardware plugin.")]
    s += [P("Packages", "h2"), table(["package", "role"], [
        ["steadywin_hardware", "ros2_control SystemInterface for the GIM drivers over SocketCAN: 8 joints, "
         "hardware services (estop, capture_zero, go_home, clear_faults, push_params), per-motor telemetry"],
        ["rover_control", "swerve_drive_controller (swerve / ackermann / spot / crab, wheel odometry); "
         "EKF configs (dual_ekf.yaml, ekf_lio_only.yaml); twist_mux.yaml"],
        ["rover_description", "URDF/xacro with measured geometry, lidar mount, ros2_control.xacro (CAN ids, inverts)"],
        ["rover_bringup", "launch files (real_bringup, drivetrain, localization, loop_closure, mapping, navigation, "
         "slam, lio_mapping), Nav2 params, behaviour tree, odom_relay.py, suspension_state_publisher.py"],
        ["wheel_control_gui", "the swerve control server + web GUI; ros2_control backend (RosBus/RosBridge), ROS 2 tab, Explore"],
        ["rover_terrain_layer", "Nav2 costmap plugin: FastDEM slope / step / roughness → cost"],
        ["rover_behaviors", "CrabWalk recovery (sideways escape without rotating)"],
        ["rover_exploration", "frontier_explorer (terrain-aware frontier exploration), AprilTag / cube tools, mission script"],
        ["third_party/FAST_LIO", "FAST-LIO2, modified: odom re-rooting, base_footprint outputs, async publishers, cov floors"],
        ["third_party/SC-PGO", "ScanContext loop closure → map → odom, octomap 2-D map"],
        ["third_party/FastDEM", "elevation mapping (local, robot-centric mode) + feature extraction"],
    ], [42, 225])]
    s += [P("Hardware", "h2"), table(["item", "details"], [
        ["Drivetrain", "4 steering GIM6010-36 (CAN 5–8) + 4 drive GIM8108-9 (CAN FL 3 · FR 4 · BL 2 · BR 1); "
         "can0 (Jetson mttcan) at 1 Mbit/s; 24 V"],
        ["Geometry", "wheel radius 0.1125 m · track 0.704 m · wheelbase 0.893 m · axles at x +0.373 / −0.520 m "
         "from base_footprint · Nav2 robot_radius 0.6636 m"],
        ["Lidar", "Livox Mid-360 at 192.168.1.117, host 192.168.1.2 (enP8p1s0); upside down, rear (−x) facing forward, "
         "pitched 20° up; on a front shaft at x 0, 0.83 m above base_footprint · ZED 2i at x 0.095 m, 0.673 m"],
        ["Other", "ZED 2i (optional: AprilTags, cubes) · SIYI RC through a Pixhawk 6C (MAVLink RC_CHANNELS)"],
    ], [30, 237])]

    # ── 2 nodes ──
    s += diagram("nodes", "2 · Nodes and topics",
                 "Who talks to whom (full stack, real_bringup ekf:=false). Solid = data topics, dashed = services / "
                 "control-plane.", "gui")
    s += section("2 · Nodes and topics", "gui")
    s += [P("2 · Key topics", "h1"), table(["topic", "type · rate", "from → to", "notes"], [
        ["/livox/lidar", "livox CustomMsg · 10 Hz", "livox driver → FAST-LIO",
         "xfer_format 1 keeps per-point timestamps (needed for deskew). Do not switch to PointCloud2."],
        ["/livox/imu", "sensor_msgs/Imu · 200 Hz", "livox driver → FAST-LIO", "accelerometer in g; FAST-LIO rescales. Queue depth 2000."],
        ["/Odometry", "nav_msgs/Odometry · 10 Hz", "FAST-LIO → SC-PGO, odom_relay / EKF, GUI",
         "pose of base_footprint in odom (gravity-aligned, origin = start pose)"],
        ["/odometry/local", "nav_msgs/Odometry", "odom_relay or EKF → Nav2", "the odometry Nav2 uses (bt_navigator, controller, smoother)"],
        ["/cloud_registered_body", "PointCloud2 · 10 Hz", "FAST-LIO → cloud_downsample, SC-PGO", "deskewed scan in base_footprint"],
        ["/fastdem/input_cloud", "PointCloud2 · 10 Hz", "cloud_downsample → FastDEM", "0.1 m voxels, rover body removed"],
        ["/fastdem/postprocess/gridmap", "grid_map · 10 Hz", "FastDEM → terrain_layer", "elevation, slope, step, roughness layers"],
        ["/cmd_vel_nav · _web · _key · _joy · /cmd_vel", "Twist", "sources → twist_mux", "see §5 for priorities"],
        ["/swerve_drive_controller/cmd_vel", "Twist (best effort)", "twist_mux → controller", "the ONLY drivetrain command input"],
        ["/swerve_drive_controller/set_mode", "String", "GUI → controller", "swerve | ackermann | spot | crab; echoed on ~/current_mode"],
        ["/e_stop", "Bool", "GUI → twist_mux lock", "true blocks every twist_mux input"],
        ["/joint_states", "JointState · 100 Hz", "joint_state_broadcaster → rsp, GUI", "8 wheel joints (+2 rockers from suspension publisher)"],
        ["/swervecontrol/telemetry", "DiagnosticArray · 10 Hz", "steadywin_hardware → GUI", "online, V, A, °C, fault per motor ('e-stop' while latched)"],
        ["/frontier_explorer/status", "String (JSON, latched)", "frontier_explorer → GUI", "waiting | exploring | complete | stopped"],
    ], [52, 38, 58, 119])]

    # ── 3 TF ──
    s += diagram("tf", "3 · TF tree", "Exactly one publisher per transform. Which node owns odom → base_footprint "
                 "depends on the launch mode.", "loc")
    s += section("3 · TF", "loc")
    s += [P("3 · Frames and who publishes them", "h1"), table(["transform", "publisher", "when"], [
        ["map → odom", "SC-PGO (laserPGO)", "real_bringup (loop_closure:=true), slam.launch.py (scan_context:=true). "
         "Identity static publisher in slam.launch.py scan_context:=false. Jumps on loop closure — nothing that drives uses it."],
        ["odom → base_footprint", "FAST-LIO (publish.tf_en = true)", "real_bringup ekf:=false · lio_mapping / slam launches"],
        ["odom → base_footprint", "ekf_filter_node_odom", "real_bringup ekf:=true (default). FAST-LIO's TF is off (tf_en: false in mid360.yaml)."],
        ["base_footprint → everything", "robot_state_publisher", "always, from the URDF + /joint_states"],
        ["rocker joints", "suspension_state_publisher", "always (unsensed, held at 0 so the wheel links exist)"],
        ["wheel joints", "joint_state_broadcaster", "with ros2_control; dummy joint_state_publisher in lio_mapping (TEMPORARY, dummy_joints:=false)"],
    ], [42, 55, 170])]
    s += [P("The lidar mount (rover_description/urdf/rover.urdf.xacro)", "h2"),
          P("livox_frame and imu_link share the rotation <b>rpy (π, +20°, π)</b>: upside down, rear facing "
            "forward, rear pitched 20° up. Verified against the accelerometer: measured gravity "
            "(−0.33, 0.00, −0.94) g in the lidar frame matches the prediction (−0.34, 0, −0.94). "
            "Measured position: livox_frame (0, 0, 0.83) m and zed2i_camera_link (0.095, 0, 0.673) m in "
            "base_footprint (base_link is 0.317 m above base_footprint). imu_link = livox_frame + "
            "R·(0.011, 0.02329, −0.04412) m (Livox manual) = (−0.025, 0.023, 0.868) m. FAST-LIO reads "
            "base_footprint → imu_link from TF, so the mount lives in the URDF only; its own "
            "extrinsic_T / extrinsic_R stay the identity lidar→IMU of the Mid-360."),
          P("<b>Change it when</b> the lidar is physically re-mounted: edit livox_joint and imu_joint "
            "together, then check /livox/imu at rest — gravity must point along the URDF's predicted "
            "'up' in the lidar frame.", "callout")]

    # ── 4 ros2_control ──
    s += diagram("ros2_control", "4 · ros2_control interfacing structure",
                 "controller_manager ↔ controllers ↔ command/state interfaces ↔ steadywin_hardware ↔ CAN ↔ GIM drivers.", "ctl")
    s += section("4 · ros2_control", "ctl")
    s += [P("4 · ros2_control in detail", "h1"),
          P("controller_manager (100 Hz) loads one hardware component, <b>SwerveControl</b> "
            "(plugin steadywin_hardware/SteadywinSystem, node <b>/swervecontrol</b>). Each cycle it calls "
            "read() (decode driver replies, poll 0xAE status round-robin), runs the active "
            "controllers, then write() (0xC2 position to steering, 0xC1 speed to drive). Only one "
            "set of controllers may claim the 8 command interfaces at a time.")]
    s += [table(["controller", "type", "claims", "state at start", "used by"], [
        ["joint_state_broadcaster", "JointStateBroadcaster", "state only", "active", "/joint_states for TF and the GUI"],
        ["swerve_drive_controller", "rover_control/SwerveDriveController", "all 8", "active",
         "Nav2, twist_mux, GUI swerve/ackermann/crab/spin (drive owner 'ros')"],
        ["manual_steer_controller", "JointGroupPositionController", "4 steer position", "inactive",
         "GUI joint path: diff, manual, test bench (drive owner 'gui')"],
        ["wheel_velocity_controller", "JointGroupVelocityController", "4 drive velocity", "inactive", "GUI joint path"],
    ], [50, 64, 26, 20, 107], colour=colors.HexColor(SECTION_COL["ctl"]))]
    s += [P("CAN map and unit conversion (ros2_control.xacro, from the road-tested GUI config)", "h2"),
          table(["joint", "CAN id", "invert", "why"], [
              ["FL/FR/BL/BR_mount_joint", "5 / 6 / 7 / 8", "true", "URDF steering axis is −z (left turn = negative joint); "
               "the drivers turn left for POSITIVE counts, exactly as the standalone GUI sends"],
              ["FL/FR/BL/BR_wheel_joint", "3 / 4 / 2 / 1", "false", "left axles −y, right +y: forward = −/+ joint velocity, "
               "which is the raw sign the GUI sends with FL/RL inverted"],
          ], [45, 28, 16, 178], colour=colors.HexColor(SECTION_COL["hw"])),
          code("counts = (rad + offset_rad + zero_offset) × (invert ? −1 : 1) × 16384 / 2π × gear_ratio      (0xC2, int32)\n"
               "rpm    = rad/s × 60 / 2π × gear_ratio × (invert ? −1 : 1)                                 (0xC1, rpm × 100, int32)")]
    s += [P("Hardware parameters", "h2"), table(["parameter", "value", "what it does", "when to change"], [
        ["zero_on_activate", "false", "false: trust the steering zero stored in the drivers by Set Home (0xB1). "
         "true: wherever the wheels point at start-up becomes 0 (software only)", "keep false; use GUI Set Home after aligning the wheels"],
        ["auto_home", "false", "write 0xB1 (flash) on configure", "never on a real rover"],
        ["steer_max_iq_A / drive_max_iq_A", "5 / 10 A", "driver current limits (pushed on configure and by push_params)", "stall issues, overheating"],
        ["steer_pos_max_speed_rpm", "60", "steering position-mode speed limit", "steering too slow / too violent"],
        ["drive_accel_rpm_s", "100", "drive speed-mode acceleration", "jerky starts"],
        ["steer.* / drive.* gains", "0 = keep driver's", "node parameters on /swervecontrol; the GUI pushes its config gains via set_parameters + ~/push_params", "tuning via the GUI's Setup tab"],
        ["rx_timeout_s", "0.5", "a motor silent this long is reported offline", "noisy bus"],
        ["steer / drive gear_ratio", "1.0", "joint ↔ motor ratio (drivers report output-side)", "if a 90° command does not give 90°"],
    ], [52, 26, 110, 79], colour=colors.HexColor(SECTION_COL["hw"]))]
    s += [P("Activation is jump-free: the plugin always reads the real steering angles for 300 ms "
            "before seeding its commands, and swerve_drive_controller seeds its targets from the "
            "measured angles with zero speed. Shutdown sends 0xCF (motors released). The "
            "'terminate called … pal_statistics' abort printed by ros2_control_node on Ctrl+C is a "
            "known Jazzy shutdown issue and happens after the release.", "callout")]

    # ── 5 control logic ──
    s += diagram("command", "5 · Command arbitration and safety",
                 "All velocity sources meet in twist_mux; the GUI's Enable / E-STOP overrides everything at the hardware.", "ctl")
    s += section("5 · Control logic", "ctl")
    s += [P("5 · Control logic", "h1"), table(["priority", "topic", "source", "notes"], [
        ["255 (lock)", "/e_stop (Bool)", "GUI E-STOP", "true blocks every input; re-sent at 1 Hz"],
        ["110", "/cmd_vel_web", "wheel_control_gui", "pad, keys, gamepad, RC; silent when idle so the mux falls through"],
        ["100", "/cmd_vel_joy", "joystick teleop", ""],
        ["90", "/cmd_vel_key", "teleop_twist_keyboard", "ros2 run teleop_twist_keyboard … -r /cmd_vel:=/cmd_vel_key"],
        ["50", "/cmd_vel", "anything (ros2 topic pub, scripts)", "added for testing"],
        ["10", "/cmd_vel_nav", "Nav2 (velocity_smoother)", "lowest: any human input wins"],
    ], [22, 34, 52, 159], colour=colors.HexColor(SECTION_COL["ctl"]))]
    s += [P("Twist meaning per controller mode (swerve_drive_controller)", "h2"),
          table(["mode", "linear.x", "linear.y", "angular.z", "GUI mode"], [
              ["swerve", "vx m/s", "vy m/s", "ω rad/s", "swerve"],
              ["spot", "–", "–", "ω rad/s", "spin"],
              ["crab", "speed m/s", "heading rad (+ left)", "–", "crab"],
              ["ackermann", "speed m/s", "rear ratio 0 … −1 (= −GUI ratio)", "steer rad (+ left)", "ackermann"],
          ], [26, 30, 62, 40, 30], colour=colors.HexColor(SECTION_COL["ctl"]))]
    s += [P("Safety rules built into the GUI bridge", "h2")] + B([
        "<b>Release latch:</b> while the GUI is disabled or E-STOPped, /swervecontrol/estop is latched "
        "(0xCF to every motor every cycle). No /cmd_vel from anywhere moves a motor until Enable.",
        "<b>Mode confirmation:</b> ackermann/crab put ANGLES in the Twist fields, so the GUI never sends such a "
        "Twist until ~/current_mode confirms the mode.",
        "<b>Back to swerve:</b> 0.25 s after the GUI goes idle it sets the controller back to swerve, before "
        "twist_mux's 0.5 s timeout hands the wheels to Nav2 / /cmd_vel, whose Twists are plain velocities.",
        "<b>Drive owner:</b> 'ros' = swerve_drive_controller active (default); 'gui' = manual_steer + "
        "wheel_velocity active for diff / manual / test bench. Follows the GUI mode; override in the ROS 2 tab.",
        "<b>Exploration</b> stops (and every Nav2 goal is cancelled) on Stop, Disable or E-STOP.",
    ])
    s += [P("swerve_drive_controller parameters (rover_bringup/config/swerve_controllers.yaml)", "h2"),
          table(["parameter", "value", "when to change"], [
              ["max_wheel_speed", "1.5 m/s", "wheel speed ceiling (all wheels scaled together)"],
              ["steer_ready_tolerance", "0.14 rad", "drive is held until every module is within this of its angle; raise if it hesitates"],
              ["cmd_timeout", "0.5 s", "no command → drive to 0, angles held"],
              ["max_linear_accel / max_angular_accel", "1.5 m/s² / 3.0 rad/s² (code defaults)", "gentler starts: lower"],
              ["max_steer_rate", "6.0 rad/s (code default)", "steering slams: lower"],
              ["steer_limit / ackermann_max_steer", "±90° / ±45°", "mechanical range"],
              ["twist_covariance_diagonal", "vx, vy 2.5e-3 · wz 1e-2", "EKF weighting of wheel odometry (ekf:=true)"],
          ], [66, 56, 145], colour=colors.HexColor(SECTION_COL["ctl"]))]

    # ── 6 GUI ──
    s += diagram("gui", "6 · wheel_control_gui (ros2_control backend)",
                 "The same Controller runs on three interchangeable buses; in ros2_control mode RosBus translates frames.", "gui")
    s += section("6 · Operator GUI", "gui")
    s += [P("6 · The operator GUI", "h1"),
          P("One code base, two homes: <b>~/Documents/steadywin-swerve-drive-control-system/wheel_control_gui</b> "
            "(run by wheel-control.service as <i>python3 main.py</i> — direct CAN, port 8080) and the "
            "ROS package <b>src/wheel_control_gui</b> (port 8081). Only one program may own can0: stop the "
            "service before any ROS drivetrain (drivetrain.launch.py refuses while it runs)."),
          table(["backend / flag", "what it does"], [
              ["--backend can (default)", "opens can0 itself (the standalone behaviour, the service)"],
              ["--sim", "simulated motors (SimBus)"],
              ["--backend ros2_control", "starts drivetrain.launch.py and drives through ros2_control"],
              ["--attach", "joins a drivetrain that is already running (real_bringup uses this)"],
              ["--mock-hardware", "drivetrain on mock_components (no motors)"],
          ], [55, 212], colour=colors.HexColor(SECTION_COL["gui"])),
          P("RosBus frame translation", "h2"),
          table(["GUI frame", "becomes in ros2_control"], [
              ["0xC2 / 0xC3 steer position", "manual_steer_controller command (joint path only)"],
              ["0xC1 drive speed", "wheel_velocity_controller command (joint path only)"],
              ["0xCF disable (all motors)", "/swervecontrol/estop = true (release latch); any motion frame clears it"],
              ["0xB1 Set Home · 0xC4 Go Home · 0xAF Clear faults", "~/capture_zero · ~/go_home · ~/clear_faults (all four steering motors)"],
              ["0xB2 0xB3 0xB5 0xB6–B9 driver params", "/swervecontrol parameters steer.* / drive.*, then ~/push_params"],
              ["0xAE / 0xA1–0xA4 reads", "replies synthesised from /joint_states + telemetry (only for motors reported online)"],
              ["0xC0 torque", "not available (no effort interface): drive held at 0"],
          ], [80, 187], colour=colors.HexColor(SECTION_COL["gui"]))]

    # ── 7 FAST-LIO ──
    s += diagram("fastlio", "7 · FAST-LIO2 pipeline", "Lidar-inertial odometry: IMU propagates, each deskewed scan corrects "
                 "the state against the incremental map.", "loc")
    s += section("7 · FAST-LIO tuning", "loc")
    s += [P("7 · FAST-LIO tuning (third_party/FAST_LIO/config/mid360.yaml)", "h1"),
          table(["parameter", "value", "what it does", "when to change"], [
              ["preprocess.blind", "0.5 m", "drop returns closer than this (shaft, lidar body)", "raise to ~0.8 to also drop chassis returns 0.5–0.8 m; lower only if you need very close structure"],
              ["point_filter_num", "1", "keep every Nth point", "2–3 if CPU-bound (lag growing), at the cost of detail"],
              ["filter_size_surf", "0.15 m", "scan voxel size used for matching", "0.3–0.5 outdoors / large spaces (faster, smoother); 0.1 in tight corridors"],
              ["filter_size_map", "0.15 m", "map voxel size", "keep ≥ filter_size_surf; raise with it"],
              ["max_iteration", "6", "iterated-EKF iterations per scan", "3 (stock) if CPU-bound"],
              ["det_range", "40 m", "ignore points beyond", "100 (stock) outdoors if long-range structure helps"],
              ["cube_side_length", "100 m", "local map extent kept in the ikd-tree", "larger for big areas (more RAM)"],
              ["acc_cov / gyr_cov", "0.1 / 0.1", "IMU measurement noise", "raise (0.5–1.0) if motor vibration disturbs the IMU (drift while wheels spin)"],
              ["b_acc_cov / b_gyr_cov", "1e-4 / 1e-4", "IMU bias random walk", "rarely"],
              ["extrinsic_T / _R", "Mid-360 internal (identity R)", "lidar → IMU inside the sensor", "never (the mount is in the URDF)"],
              ["timestamp_unit / scan_rate", "3 (ns) / 10 Hz", "per-point time units", "never with the Mid-360"],
              ["publish.tf_en", "false (launch overrides)", "publish odom → base_footprint", "set by the launch: true for ekf:=false / mapping launches"],
              ["pose_cov_floor_position / _orientation", "4e-4 m² / 1e-5 rad²", "minimum covariance on /Odometry (EKF weighting)", "only with the EKF: raise if steppy, lower if lagging"],
          ], [52, 36, 78, 101], colour=colors.HexColor(SECTION_COL["loc"]))]
    s += [P("Two fixes that made FAST-LIO stable on this machine: (1) CycloneDDS "
            "<b>AllowMulticast = spdp</b> — with 'true', DDS data went out as multicast on Wi-Fi and a "
            "laptop RViz starved even local traffic (IMU 94 Hz, 6 s late, 18 m drift); (2) FAST-LIO "
            "publishes from worker threads (async_publisher.hpp) and queues 2000 IMU samples, so a slow "
            "subscriber can never stall the estimator. Measured afterwards: 10 Hz, ~85 ms lag, "
            "&lt; 1 cm drift standing still with RViz attached. In RViz use Best Effort, depth 1 for clouds.", "callout"),
          P("Health check", "h2"),
          code("ros2 topic hz /livox/imu      # 200 Hz\nros2 topic hz /Odometry       # 10 Hz\n"
               "Keep the rover still ~10 s after start (gravity + bias initialisation).")]

    # ── 8 mapping ──
    s += section("8 · Mapping", "map")
    s += [P("8 · Mapping: self filter, FastDEM, SC-PGO", "h1"),
          P("cloud_downsample (third_party/FAST_LIO/scripts/cloud_downsample.py)", "h2"),
          table(["parameter", "value", "what / when"], [
              ["voxel_size", "0.1 m", "one point per FastDEM cell; keep equal to FastDEM resolution"],
              ["self_filter", "true", "drop the rover's own returns (shaft, wheel modules, rocker arms) before FastDEM"],
              ["self_box_min / self_box_max", "[−0.80, −0.50, −0.15] … [0.55, 0.50, 1.20] m", "base_footprint box; grow it if RViz still shows the rover in the costmap, shrink if real obstacles next to the wheels vanish"],
          ], [45, 70, 152], colour=colors.HexColor(SECTION_COL["map"])),
          P("FastDEM (third_party/FastDEM/ros2/config/local_mapping.yaml)", "h2"),
          table(["parameter", "value", "what / when"], [
              ["mapping.mode", "local", "robot-centric map in odom, driven by odom → base_footprint (never by SC-PGO's jumping map)"],
              ["map width / height / resolution", "25 × 25 m · 0.1 m", "larger for faster driving; resolution = cloud voxel"],
              ["point_filter range_min / range_max", "0.2 / 10 m", "sensor range used"],
              ["point_filter z_min / z_max", "−3 / 3 m", "height window relative to base"],
              ["mapping.type", "kalman_filter", "per-cell elevation fusion (min/max variance 1e-4 / 1e-2 m²)"],
              ["feature_extraction.analysis_radius", "0.35 m", "window for slope / step / roughness; larger = smoother, less sensitive"],
              ["raycasting.enabled", "true", "clears cells seen through (moving obstacles)"],
          ], [55, 45, 167], colour=colors.HexColor(SECTION_COL["map"])),
          P("SC-PGO loop closure (third_party/SC-PGO/launch/scan_context.launch.py)", "h2"),
          table(["parameter", "value", "what / when"], [
              ["keyframe_meter_gap", "0.5 m", "new keyframe every N metres"],
              ["sc_dist_thres", "0.3", "ScanContext acceptance distance: lower = fewer, safer loops"],
              ["sc_max_radius", "80 m", "descriptor radius: ~80 outdoor, 20–40 indoor"],
              ["save_directory", "~/sc_pgo_data/", "keyframes and poses"],
          ], [45, 30, 192], colour=colors.HexColor(SECTION_COL["map"]))]

    # ── 9 Nav2 ──
    s += diagram("nav2", "9 · Nav2 pipeline", "Terrain costs from FastDEM → costmaps (both in odom) → Smac planner → "
                 "MPPI → velocity smoother → twist_mux.", "nav")
    s += section("9 · Navigation tuning", "nav")
    s += [P("9 · Nav2 tuning (rover_bringup/config/nav2_params_ground.yaml)", "h1"),
          table(["parameter", "value", "what it does", "when to change"], [
              ["robot_radius + footprint_padding", "0.6636 + 0.03 m", "every cell within 0.694 m of an obstacle is LETHAL", "to pass closer to obstacles: lower these (not the inflation)"],
              ["inflation_radius", "0.70 m", "soft cost gradient beyond the lethal band (≈ 6 mm now)", "raise (0.75–0.9) for paths that keep further away"],
              ["cost_scaling_factor", "9 local / 3 global", "how fast inflation cost decays", "higher = tighter to obstacles"],
              ["terrain max_slope_deg", "20°", "slope above → lethal", "raise for a rover that climbs more; lower on loose soil"],
              ["terrain max_step_height", "0.15 m", "step above → lethal", "wheel radius 0.11 m: ≤ 0.15 is safe"],
              ["terrain max_roughness", "0.05 m", "plane-fit std-dev above → lethal", "raise outdoors on rocky ground if everything is lethal"],
              ["mark_unknown_as_lethal", "false", "unknown terrain is not an obstacle", "true for cautious operation"],
              ["local costmap", "6 × 6 m rolling, 0.1 m, 5 Hz", "what MPPI sees", "larger for faster driving"],
              ["global costmap", "40 × 40 m fixed, odom, tracks unknown", "what the planner and the explorer see", "goals beyond ±20 m of the start cannot be planned"],
              ["MPPI (FollowPath)", "Omni · 20 Hz · 40 × 0.05 s · 2000 samples", "local trajectory optimiser", "time_steps × model_dt = horizon"],
              ["MPPI vx / vy / wz max", "0.45 · 0.12 · 0.9", "velocity limits", "raise vy to use more strafing"],
              ["velocity_smoother", "50 Hz · max accel 0.7 / 0.5 / 1.0", "open-loop smoothing of Nav2 output", "gentler / sharper Nav2 motion"],
              ["goal checker", "xy 0.2 m · yaw 0.1 rad", "goal reached tolerance", ""],
              ["progress checker", "0.3 m in 15 s", "abort when stuck", "raise on slow terrain"],
              ["planner (SmacPlanner2D)", "tolerance 0.5 · allow_unknown · 2 s", "global path", ""],
          ], [46, 55, 76, 90], colour=colors.HexColor(SECTION_COL["nav"]))]

    # ── 10 exploration ──
    s += section("10 · Exploration", "nav")
    s += [P("10 · Frontier exploration (rover_exploration)", "h1"),
          P("A frontier is a traversable cell next to unknown space in the global costmap. Every "
            "planning_period the explorer clusters frontiers, scores them "
            "(score = w_distance·d − w_size·√cells + w_cost·mean terrain cost; lower is better), "
            "sends the best as a NavigateToPose goal facing the unknown region, keeps it until "
            "reached / failed or a clearly better one appears (switch_margin), and blacklists "
            "failures. It stops when no reachable frontier is left. The GUI's <b>Explore</b> button "
            "starts it (requires Nav2 running and the GUI enabled; it sets swerve mode) and stops it — "
            "cancelling every Nav2 goal — on Stop, Disable or E-STOP."),
          table(["parameter (config/exploration.yaml)", "value", "when to change"], [
              ["costmap_topic", "/global_costmap/costmap", ""],
              ["max_traversable_cost", "90", "cells above are not frontier candidates"],
              ["min_frontier_cells", "12", "raise if it chases noise at the map edge"],
              ["w_distance / w_size / w_cost", "1.0 / 0.35 / 0.05", "raise w_cost to avoid rough / sloped frontiers"],
              ["min_goal_distance / blacklist_radius", "1.0 / 1.5 m", ""],
              ["planning_period / switch_margin", "3 s / 0.25", "lower margin = more willing to switch goals"],
          ], [80, 50, 137], colour=colors.HexColor(SECTION_COL["nav"])),
          P("Exploration needs the rover on the ground: on a stand the map never changes and Nav2 spins "
            "the wheels in the air.", "callout")]

    # ── 11 launch ──
    s += diagram("launch", "11 · Launch files", "real_bringup starts every stage in dependency order; mapping-only launches "
                 "on the right.", "gui")
    s += section("11 · Launch & operation", "gui")
    s += [P("11 · How to run it", "h1"),
          code("# every terminal: source ~/ARCh_rover_real_ws/install/setup.bash (the ~/.bashrc does this —\n"
               "#   a terminal opened BEFORE a new package was built must re-source)\n"
               "sudo systemctl stop wheel-control.service                     # free can0\n"
               "ros2 launch livox_ros_driver2 msg_MID360_launch.py             # lidar\n"
               "ros2 launch rover_bringup real_bringup.launch.py ekf:=false    # full stack, FAST-LIO only\n"
               "#   GUI http://<jetson-ip>:8081 → Enable → RViz goal or Explore\n"
               "ros2 launch rover_bringup slam.launch.py [scan_context:=false]  # mapping only (starts the lidar)\n"
               "ros2 run wheel_control_gui wheel_control_gui --backend ros2_control [--mock-hardware]\n"
               "ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.1}}\"   # after Enable\n"
               "~/ARCh_rover_real_ws/tools/kill_stack.sh && pkill -f livox_ros_driver2_node   # stop everything"),
          table(["real_bringup argument", "default", "meaning"], [
              ["ekf", "true", "false = FAST-LIO only (TF from FAST-LIO, odom_relay for Nav2)"],
              ["wheel_odometry", "true", "false = EKF on FAST-LIO + gyro only (ekf_lio_only.yaml)"],
              ["use_mock_hardware", "false", "mock_components instead of CAN"],
              ["navigation / loop_closure", "true / true", "Nav2 / SC-PGO on or off"],
              ["gui / gui_port", "true / 8081", "wheel_control_gui (attached)"],
              ["zero_on_activate", "false", "see §4"],
              ["can_interface / bitrate / bring_up_can", "can0 / 1000000 / true", "'[can] can0 NOT AVAILABLE' is harmless when another process already configured the link"],
              ["config_file / rviz", "mid360.yaml / false", ""],
          ], [60, 40, 167]),
          P("Never run two drivetrains: real_bringup, drivetrain.launch.py and "
            "'ros2 run wheel_control_gui … --backend ros2_control' each start one. Two "
            "/controller_manager nodes make the spawners fail ('Failed loading / configure "
            "joint_state_broadcaster').", "callout")]

    # ── 12 network + troubleshooting ──
    s += section("12 · Network & troubleshooting", "hw")
    s += [P("12 · Network, DDS and troubleshooting", "h1"),
          table(["setting", "value", "why"], [
              ["~/Scripts/cyclonedds.xml AllowMulticast", "spdp", "discovery only by multicast; data unicast (local = loopback). 'true' let Wi-Fi congestion stall local traffic"],
              ["SocketReceiveBufferSize", "min 16 MB", "needs net.core.rmem_max ≥ 16 MB"],
              ["/etc/sysctl.d/60-zed-buffers.conf rmem_max", "2147483647", "the ZED installer had lowered it to 1 MB, which broke every DDS participant"],
              ["ROS_DOMAIN_ID / RMW", "0 / rmw_cyclonedds_cpp", "set in ~/.bashrc; laptops must match"],
              ["Mid-360 network", "lidar 192.168.1.117, host 192.168.1.2 (enP8p1s0, profile 'Rover')", "ws_livox/.../MID360_config.json"],
          ], [70, 60, 137], colour=colors.HexColor(SECTION_COL["hw"])),
          P("Troubleshooting", "h2"),
          table(["symptom", "check / fix"], [
              ["package 'wheel_control_gui' not found", "terminal opened before the build: source ~/ARCh_rover_real_ws/install/setup.bash"],
              ["REFUSING to open the CAN bus", "wheel-control.service owns can0: sudo systemctl stop wheel-control.service"],
              ["spawner fails (joint_state_broadcaster)", "a second controller_manager is running: kill_stack.sh, then launch once"],
              ["motors do not move on cmd_vel", "GUI not enabled (release latched) · E-STOP · RC/GUI input winning the mux · swerve_drive_controller not active"],
              ["FAST-LIO drifts / lags", "ros2 topic hz /livox/imu = 200 Hz? AllowMulticast spdp? rover still during first 10 s? motor vibration → raise acc_cov/gyr_cov"],
              ["costmap all lethal around the rover", "self filter box (§8); rover on a stand sees a drop and the stand itself"],
              ["Nav2 'Start occupied'", "rover inside an inflated obstacle; CrabWalk recovery slides it out"],
              ["GUI shows motors offline", "ROS 2 tab → telemetry; CAN wiring / 24 V; 'e-stop' status = latched, not offline"],
          ], [70, 197], colour=colors.HexColor(SECTION_COL["hw"]))]
    return s


def build_text_pdf(path):
    doc = BaseDocTemplate(path, pagesize=PAGE, leftMargin=M, rightMargin=M,
                          topMargin=13 * mm, bottomMargin=11 * mm,
                          title="ARCh Rover — Jetson workspace guide", author="ARCh rover team")
    frame = Frame(M, 11 * mm, W - 2 * M, H - 24 * mm, id="f", leftPadding=0, rightPadding=0,
                  topPadding=0, bottomPadding=0)
    doc.addPageTemplates([PageTemplate("cover", [frame], onPage=on_cover),
                          PageTemplate("normal", [frame], onPageEnd=on_page)])
    cover_frame = Frame(105 * mm, 11 * mm, W - 105 * mm - M, H - 24 * mm, id="c",
                        leftPadding=0, rightPadding=0, topPadding=0, bottomPadding=0)
    doc.pageTemplates[0].frames = [cover_frame]
    doc.build(build_story())


def stamp_diagrams(text_pdf, vec, out):
    reader = PdfReader(text_pdf)
    writer = PdfWriter()
    slots = {p: name for p, name in DIAGRAM_PAGES}
    box_x, box_y = M + 4 * mm, 11 * mm + 4 * mm
    box_w, box_h = W - 2 * M - 8 * mm, H - 24 * mm - 40 - 9 * mm
    for i, page in enumerate(reader.pages, start=1):
        if i in slots:
            d = PdfReader(vec[slots[i]]).pages[0]
            dw, dh = float(d.mediabox.width), float(d.mediabox.height)
            sc = min(box_w / dw, box_h / dh)
            tx = box_x + (box_w - dw * sc) / 2
            ty = box_y + (box_h - dh * sc) / 2
            page.merge_transformed_page(d, Transformation().scale(sc).translate(tx, ty))
        writer.add_page(page)
    writer.add_metadata({"/Title": "ARCh Rover — Jetson workspace guide"})
    with open(out, "wb") as f:
        writer.write(f)


if __name__ == "__main__":
    img = os.path.join(HERE, "img")
    diagrams.render_all(img)
    vec = {}
    for name in ("system", "nodes", "tf", "ros2_control", "command", "gui", "fastlio", "nav2", "launch"):
        src, pdf = os.path.join(img, name + ".dot"), os.path.join(img, name + ".pdf")
        subprocess.run(["dot", "-Tpdf", src, "-o", pdf], check=True)
        vec[name] = pdf
    tmp = os.path.join(HERE, "text.pdf")
    build_text_pdf(tmp)
    stamp_diagrams(tmp, vec, OUT)
    print("wrote", OUT, "diagram pages:", DIAGRAM_PAGES)
